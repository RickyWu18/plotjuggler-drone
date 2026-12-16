// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/decode.hpp"

#include <array>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include "common/collector_set.hpp"
#include "common/walker.hpp"
#include "pj_drone_core/ardupilot_new/common/le.hpp"
#include "pj_drone_core/ardupilot_new/common/value_codec.hpp"

namespace pj_drone::ardupilot_new {

namespace {

using detail::readLe;
using detail::readText;

constexpr size_t kNoTopic = std::numeric_limits<size_t>::max();
constexpr size_t kMaxFields = 16;

SampleValue decodeNative(const uint8_t* p, char fmt) {
  switch (fmt) {
    case 'Q':
      return readLe<uint64_t>(p);
    case 'q':
      return readLe<int64_t>(p);
    case 'd':
      return readLe<double>(p);
    case 'f':
      return readLe<float>(p);
    case 'g':
      return static_cast<float>(float16ToDouble(readLe<uint16_t>(p)));
    case 'I':
    case 'E':
      return readLe<uint32_t>(p);
    case 'i':
    case 'L':
    case 'e':
      return readLe<int32_t>(p);
    case 'H':
    case 'C':
      return readLe<uint16_t>(p);
    case 'h':
    case 'c':
      return readLe<int16_t>(p);
    case 'B':
    case 'M':
      return readLe<uint8_t>(p);
    case 'b':
      return readLe<int8_t>(p);
    default:
      return 0.0;
  }
}

/// How to read one delivered field out of a payload.
struct FieldOp {
  uint16_t offset = 0;
  uint8_t size = 0;
  char fmt = 0;
  bool is_string = false;
  bool scaled = false;
  double scale = 1.0;

  SampleValue read(const uint8_t* payload) const {
    const uint8_t* p = payload + offset;
    if (is_string) {
      return readText(p, size);
    }
    return scaled ? SampleValue(decodeDouble(p, fmt) * scale) : decodeNative(p, fmt);
  }
};

/// Everything the hot loop needs for one message id, resolved once from the schema.
struct MessagePlan {
  const MessageSchema* schema = nullptr;  // null: no row of this id is read
  bool has_topic = false;                 // false for a message that only describes the log (UNIT, FILE, ...)
  std::vector<FieldOp> ops;
  int time_offset = -1;                  // payload offset of TimeUS
  int instance_offset = -1;              // payload offset of the instance column
  int mode_offset = -1;                  // payload offset of MODE.Mode: the row gets its name as a last value
  std::vector<std::string> mode_labels;  // by mode number; filled together with mode_offset
  size_t topic = kNoTopic;               // the topic of a message without instances
  std::vector<size_t> instance_topics;   // by instance value; filled for a message with instances
};

class Decoder {
 public:
  Decoder(
      ByteSpan log, const LogInfo& info, const DecodeOptions& options, TopicSink& sink,
      detail::CollectorSet& collectors)
      : log_(log),
        info_(info),
        sink_(sink),
        collectors_(collectors),
        gps_offset_ns_(options.use_gps_time ? info.gps_offset_ns.value_or(0) : 0),
        mode_table_(resolveModeOverride(options.mode_overrides, info.vehicle)),
        metadata_(chooseLogMetadata(options.log_metadata, info.vehicle.type)) {
    for (const MessageSchema& message : info.messages) {
      if (message.count == 0) {
        continue;
      }
      MessagePlan& plan = plans_[message.id];
      plan.schema = &message;
      if (message.time_field >= 0) {
        plan.time_offset = message.fields[static_cast<size_t>(message.time_field)].offset;
      }
      if (message.role == MessageRole::kData) {
        declare(message, options.hash_instance);
      }
    }
  }

  size_t topicCount() const {
    return topic_count_;
  }
  size_t seriesCount() const {
    return series_count_;
  }
  uint64_t samples() const {
    return samples_;
  }
  bool stoppedBySink() const {
    return sink_refused_;
  }

  /// Only a definition the prescan kept is adopted, so the walk frames packets exactly as the prescan did.
  bool onFmt(const uint8_t* payload) {
    const MessageSchema* schema = info_.find(payload[0]);
    if (schema == nullptr || schema->length != payload[1]) {
      return false;
    }
    if (!bound_[schema->id]) {
      bound_[schema->id] = true;
      collectors_.bind(*schema);
    }
    return true;
  }

  bool onPacket(uint8_t id, const uint8_t* payload, size_t payload_len) {
    const MessagePlan& plan = plans_[id];
    if (plan.schema == nullptr || plan.schema->payload_size > payload_len) {
      return true;
    }

    // A row without a TimeUS column takes the time of the last data row that had one.
    int64_t row_time_ns = last_boot_time_ns_;
    if (plan.time_offset >= 0) {
      row_time_ns = static_cast<int64_t>(readLe<uint64_t>(payload + plan.time_offset) * 1000U);
      if (plan.has_topic) {
        last_boot_time_ns_ = row_time_ns;
      }
    }

    if (plan.has_topic && !deliver(plan, payload)) {
      sink_refused_ = true;
      return false;
    }
    if (collectors_.subscribed(id)) {
      const RowView row(*plan.schema, payload, static_cast<size_t>(payload - log_.data), row_time_ns);
      return collectors_.dispatch(row);
    }
    return true;
  }

 private:
  /// Hands one row to the sink; false when the sink refuses it.
  bool deliver(const MessagePlan& plan, const uint8_t* payload) {
    size_t topic = plan.topic;
    if (plan.instance_offset >= 0) {
      topic = plan.instance_topics[payload[plan.instance_offset]];
      if (topic == kNoTopic) {
        return true;  // an instance the prescan did not see: not from this log
      }
    }

    std::array<SampleValue, kMaxFields + 1> values;  // the log's fields and a derived "ModeName"
    size_t count = plan.ops.size();
    for (size_t i = 0; i < count; i++) {
      values[i] = plan.ops[i].read(payload);
    }
    if (plan.mode_offset >= 0) {
      values[count++] = std::string_view(plan.mode_labels[payload[plan.mode_offset]]);
    }
    samples_ += count;
    return sink_.append(topic, last_boot_time_ns_ + gps_offset_ns_, values.data(), count);
  }

  void declare(const MessageSchema& message, bool hash_instance) {
    MessagePlan& plan = plans_[message.id];
    plan.has_topic = true;

    const MessageMetadata* doc = nullptr;
    if (metadata_ != nullptr) {
      const auto known = metadata_->messages.find(message.name);
      doc = known == metadata_->messages.end() ? nullptr : &known->second;
    }

    TopicDecl decl;
    decl.schema = &message;
    if (doc != nullptr) {
      decl.description = doc->description;
    }
    for (const FieldSchema& field : message.fields) {
      if (field.isArray()) {
        continue;
      }
      FieldOp op;
      op.offset = field.offset;
      op.size = field.size;
      op.fmt = field.fmt;
      op.is_string = field.isString();
      op.scaled = field.scaled();
      op.scale = field.scale;
      plan.ops.push_back(op);
      TopicField topic_field{field.name, field.type, field.unit, {}};
      if (doc != nullptr) {
        const auto known = doc->fields.find(field.name);
        if (known != doc->fields.end()) {
          topic_field.description = known->second.description;
          if (topic_field.unit.empty()) {
            topic_field.unit = known->second.unit;  // the log's own unit wins: the values are in it
          }
        }
      }
      decl.fields.push_back(std::move(topic_field));
    }
    // The vehicle is known before the first row, so every MODE row is named as it is read.
    const int mode_field = message.name == "MODE" ? message.findField("Mode", formatIsUnsignedByte) : -1;
    if (mode_field >= 0) {
      plan.mode_offset = message.fields[static_cast<size_t>(mode_field)].offset;
      for (int mode = 0; mode < 256; mode++) {
        plan.mode_labels.push_back(modeLabel(mode_table_, mode));
      }
      decl.fields.push_back({"ModeName", ValueType::kString, {}, {}});
    }

    if (message.instance_field < 0) {
      decl.name = message.name;
      plan.topic = sink_.declareTopic(decl);
      topic_count_++;
      series_count_ += decl.fields.size();
      return;
    }
    plan.instance_offset = message.fields[static_cast<size_t>(message.instance_field)].offset;
    plan.instance_topics.assign(256, kNoTopic);
    for (const uint8_t instance : message.instances) {
      decl.name = message.name + "/" + (hash_instance ? "#" : "") + std::to_string(instance);
      decl.instance = instance;
      plan.instance_topics[instance] = sink_.declareTopic(decl);
      topic_count_++;
      series_count_ += decl.fields.size();
    }
  }

  ByteSpan log_;
  const LogInfo& info_;
  TopicSink& sink_;
  detail::CollectorSet& collectors_;
  const int64_t gps_offset_ns_;
  const ModeOverride* const mode_table_;  // names the MODE rows; null when the log's vehicle has no table
  const LogMetadata* const metadata_;     // describes the topics; null when none applies
  std::array<MessagePlan, 256> plans_;
  std::array<bool, 256> bound_{};
  bool sink_refused_ = false;
  int64_t last_boot_time_ns_ = 0;
  size_t topic_count_ = 0;
  size_t series_count_ = 0;
  uint64_t samples_ = 0;
};

}  // namespace

DecodeResult decode(
    ByteSpan log, const LogInfo& info, const DecodeOptions& options, TopicSink& sink,
    const std::vector<Collector*>& collectors) {
  detail::CollectorSet collector_set(collectors);
  Decoder decoder(log, info, options, sink, collector_set);
  uint64_t skipped_bytes = 0;
  DecodeResult result;
  result.status = detail::walk(log, decoder, options.progress, skipped_bytes);
  if (result.status == Status::kStopped) {
    // Either the sink refused a row or a collector asked to stop.
    result.status = decoder.stoppedBySink() ? Status::kSinkError : Status::kStopped;
  }
  collector_set.finish(info, log);
  result.samples = decoder.samples();
  result.topics = decoder.topicCount();
  result.series = decoder.seriesCount();
  return result;
}

}  // namespace pj_drone::ardupilot_new
