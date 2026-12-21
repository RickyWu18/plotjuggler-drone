// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot/decode.hpp"

#include <array>
#include <cassert>
#include <limits>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "pj_drone_core/ardupilot/walk/le.hpp"
#include "pj_drone_core/ardupilot/walk/value_codec.hpp"
#include "pj_drone_core/ardupilot/walk/walk.hpp"

namespace pj_drone::ardupilot {

namespace {

constexpr size_t kNoTopic = std::numeric_limits<size_t>::max();

bool isLogMetadata(std::string_view message_name) {
  return message_name == "UNIT" || message_name == "MULT" || message_name == "FMTU" || message_name == "FILE";
}

struct FieldOp {
  uint16_t offset = 0;
  uint8_t size = 0;
  FormatInfo format{};  // a copy: the hot loop reads it without following a pointer
  bool is_string = false;
  bool scaled = false;
  double scale = 1.0;

  SampleValue read(const uint8_t* payload) const {
    const uint8_t* p = payload + offset;
    if (is_string) {
      return detail::readText(p, size);
    }
    return scaled ? SampleValue(readNumber(p, format) * scale) : readNative(p, format);
  }
};

// Resolved once per message id so the per-row path does no lookups.
struct MessagePlan {
  const MessageInfo* message = nullptr;
  std::vector<FieldOp> ops;
  int instance_offset = -1;
  int mode_offset = -1;
  std::vector<std::string> mode_labels;
  TopicDecl decl;  // name and instance are filled in at declaration
  size_t topic = kNoTopic;
  std::vector<size_t> instance_topics;
};

class TopicWriter final : public Collector {
 public:
  TopicWriter(const PrescanResult& info, const DecodeOptions& options, TopicSink& sink)
      : sink_(sink),
        gps_offset_ns_(options.use_gps_time ? info.gps_offset_ns.value_or(0) : 0),
        hash_instance_(options.hash_instance),
        mode_table_(resolveModeOverride(options.mode_overrides, info.vehicle)) {
    const LogMetadata* metadata = chooseLogMetadata(options.log_metadata, info.vehicle.type);
    for (const MessageInfo& message : info.messages()) {
      if (!isLogMetadata(message.layout.name)) {
        prepare(message, metadata);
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
  std::optional<int64_t> lastBootNs() const {
    return last_boot_ns_;
  }
  int64_t timeOffset() const {
    return gps_offset_ns_;
  }
  const ModeOverride* modeTable() const {
    return mode_table_;
  }

  // Guards against a log that is not the one the prescan read.
  bool wants(const MessageLayout& layout) override {
    const MessageInfo* message = plans_[layout.id].message;
    return message != nullptr && message->layout.sameDefinition(layout);
  }

  Action onRow(const RowView& row) override {
    if (const std::optional<int64_t> boot = row.bootNs()) {
      last_boot_ns_ = *boot;
    }
    MessagePlan& plan = plans_[row.layout().id];
    const uint8_t* payload = row.payload().data;

    size_t* topic = &plan.topic;
    int instance = -1;
    if (plan.instance_offset >= 0) {
      instance = payload[plan.instance_offset];
      topic = &plan.instance_topics[static_cast<size_t>(instance)];
    }
    if (*topic == kNoTopic) {
      *topic = declare(plan, instance);
    }
    std::array<SampleValue, kMaxFmtFields + 1> values;  // +1 for "ModeName"
    size_t count = plan.ops.size();
    for (size_t i = 0; i < count; i++) {
      values[i] = plan.ops[i].read(payload);
    }
    if (plan.mode_offset >= 0) {
      values[count++] = std::string_view(plan.mode_labels[payload[plan.mode_offset]]);
    }
    samples_ += count;
    return sink_.append(*topic, last_boot_ns_.value_or(0) + gps_offset_ns_, values.data(), count) ? Action::kContinue
                                                                                                  : Action::kFail;
  }

 private:
  void prepare(const MessageInfo& message, const LogMetadata* metadata) {
    const MessageLayout& layout = message.layout;
    MessagePlan& plan = plans_[layout.id];
    plan.message = &message;

    const MessageMetadata* doc = nullptr;
    if (metadata != nullptr) {
      const auto known = metadata->messages.find(layout.name);
      doc = known == metadata->messages.end() ? nullptr : &known->second;
    }

    TopicDecl& decl = plan.decl;
    if (doc != nullptr) {
      decl.description = doc->description;
    }
    for (size_t i = 0; i < layout.fields.size(); i++) {
      const FieldLayout& field = layout.fields[i];
      const FieldInfo& resolved = message.fields[i];
      if (field.format->kind == FieldKind::kArray) {
        continue;
      }
      FieldOp op;
      op.offset = field.offset;
      op.size = field.size;
      op.format = *field.format;
      op.is_string = field.format->kind == FieldKind::kString;
      op.scaled = resolved.scale != 1.0;
      op.scale = resolved.scale;
      plan.ops.push_back(op);
      TopicField topic_field{field.name, resolved.type, resolved.unit, {}};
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
    // Labels are precomputed for all 256 values so naming a MODE row is a table lookup.
    const int mode_field = layout.name == "MODE" ? layout.findField("Mode") : -1;
    if (mode_field >= 0) {
      const FieldLayout& mode = layout.fields[static_cast<size_t>(mode_field)];
      if (mode.format->kind == FieldKind::kNumber && mode.format->native == ValueType::kUint8) {
        plan.mode_offset = mode.offset;
        for (int number = 0; number < 256; number++) {
          plan.mode_labels.push_back(modeLabel(mode_table_, number));
        }
        decl.fields.push_back({"ModeName", ValueType::kString, {}, {}});
      }
    }

    assert(plan.ops.size() + (plan.mode_offset >= 0 ? 1 : 0) <= kMaxFmtFields + 1);  // fits onRow's value buffer

    if (message.instance_field >= 0) {
      plan.instance_offset = layout.fields[static_cast<size_t>(message.instance_field)].offset;
      plan.instance_topics.assign(256, kNoTopic);
    }
  }

  size_t declare(MessagePlan& plan, int instance) {
    TopicDecl& decl = plan.decl;
    const std::string& name = plan.message->layout.name;
    decl.name = instance < 0 ? name : name + "/" + (hash_instance_ ? "#" : "") + std::to_string(instance);
    decl.instance = instance;
    topic_count_++;
    series_count_ += decl.fields.size();
    return sink_.declareTopic(decl);
  }

  TopicSink& sink_;
  const int64_t gps_offset_ns_;
  const bool hash_instance_;
  const ModeOverride* const mode_table_;
  std::array<MessagePlan, 256> plans_;
  std::optional<int64_t> last_boot_ns_;
  size_t topic_count_ = 0;
  size_t series_count_ = 0;
  uint64_t samples_ = 0;
};

}  // namespace

DecodeResult decode(
    ByteSpan log, const PrescanResult& info, const DecodeOptions& options, TopicSink& sink,
    const std::vector<Collector*>& collectors) {
  TopicWriter writer(info, options, sink);
  std::vector<Collector*> all{&writer};
  all.insert(all.end(), collectors.begin(), collectors.end());

  DecodeResult result;
  result.status = walk(log, all, options.progress).status;
  if (!sink.finish()) {
    result.status = Status::kFailed;
  }
  result.samples = writer.samples();
  result.topics = writer.topicCount();
  result.series = writer.seriesCount();
  result.last_boot_ns = writer.lastBootNs();
  result.time_offset_ns = writer.timeOffset();
  result.mode_table = writer.modeTable();
  return result;
}

}  // namespace pj_drone::ardupilot
