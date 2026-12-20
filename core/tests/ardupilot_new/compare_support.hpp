// SPDX-License-Identifier: MIT

#pragma once

// Runs a log through the old Parser and through the new prescan + decode, and reduces what each delivers to one digest
// per topic, so the two can be compared without keeping the samples (a log can be a gigabyte).

#include <cstdint>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <type_traits>
#include <variant>
#include <vector>

#include "pj_drone_core/ardupilot/parser.hpp"
#include "pj_drone_core/ardupilot_new/collectors/arm_collector.hpp"
#include "pj_drone_core/ardupilot_new/collectors/file_collector.hpp"
#include "pj_drone_core/ardupilot_new/collectors/gps_offset_collector.hpp"
#include "pj_drone_core/ardupilot_new/collectors/message_collector.hpp"
#include "pj_drone_core/ardupilot_new/collectors/mode_collector.hpp"
#include "pj_drone_core/ardupilot_new/collectors/parameter_collector.hpp"
#include "pj_drone_core/ardupilot_new/collectors/vehicle_collector.hpp"
#include "pj_drone_core/ardupilot_new/decode.hpp"
#include "pj_drone_core/ardupilot_new/prescan.hpp"
#include "pj_drone_core/ardupilot_new/walk/walk.hpp"

namespace compare_support {

/// What one topic received: its declared fields and an order-sensitive hash of every row.
struct TopicDigest {
  std::vector<std::string> fields;  // "name|type|unit|description"
  std::string message_description;
  uint64_t rows = 0;
  uint64_t hash = 14695981039346656037ULL;
  std::string first_difference_hint;  // the first row as text, to see what a mismatch is about
};
using Digests = std::map<std::string, TopicDigest>;

inline void mix(uint64_t& hash, const void* data, size_t size) {
  const auto* p = static_cast<const uint8_t*>(data);
  for (size_t i = 0; i < size; i++) {
    hash = (hash ^ p[i]) * 1099511628211ULL;
  }
}

template <class Variant>
void mixValue(uint64_t& hash, const Variant& value) {
  const size_t index = value.index();
  mix(hash, &index, sizeof(index));
  std::visit(
      [&](const auto& x) {
        if constexpr (std::is_same_v<std::decay_t<decltype(x)>, std::string_view>) {
          mix(hash, x.data(), x.size());
        } else {
          mix(hash, &x, sizeof(x));
        }
      },
      value);
}

template <class Variant>
std::string rowText(int64_t timestamp_ns, const Variant* values, size_t count) {
  std::ostringstream out;
  out << "ts=" << timestamp_ns;
  for (size_t i = 0; i < count; i++) {
    out << " ";
    std::visit(
        [&](const auto& x) {
          if constexpr (std::is_same_v<std::decay_t<decltype(x)>, std::string_view>) {
            out << x;
          } else {
            out << +x;
          }
        },
        values[i]);
  }
  return out.str();
}

inline std::string fieldKey(const std::string& name, int type, const std::string& unit, const std::string& text) {
  return name + "|" + std::to_string(type) + "|" + unit + "|" + text;
}

/// Receives from the old Parser. What the old parser delivers through declareGroup() and describeGroup() is what the
/// new core puts in TopicDecl, so both end up in the same "name|type|unit|description" key per field.
class OldDigestSink : public pj_drone::ardupilot::SampleSink {
 public:
  size_t declareGroup(const std::string& name, const std::vector<pj_drone::ardupilot::FieldSpec>& fields) override {
    names_.push_back(name);
    specs_.push_back(fields);
    descriptions_.emplace_back();
    digests_.emplace_back();
    return digests_.size() - 1;
  }

  void describeGroup(size_t group, const pj_drone::ardupilot::GroupDescription& description) override {
    descriptions_[group] = description;
  }

  bool append(
      size_t group, int64_t timestamp_ns, const pj_drone::ardupilot::SampleValue* values, size_t count) override {
    TopicDigest& digest = digests_[group];
    digest.rows++;
    if (digest.rows == 1) {
      digest.first_difference_hint = rowText(timestamp_ns, values, count);
    }
    mix(digest.hash, &timestamp_ns, sizeof(timestamp_ns));
    for (size_t i = 0; i < count; i++) {
      mixValue(digest.hash, values[i]);
    }
    return true;
  }

  Digests take() {
    Digests result;
    for (size_t i = 0; i < names_.size(); i++) {
      const auto& specs = specs_[i];
      const auto& description = descriptions_[i];
      digests_[i].message_description = description ? description->description : std::string();
      for (size_t f = 0; f < specs.size(); f++) {
        // A described group carries the field's effective unit (the log's, else the metadata's) and its description.
        const std::string unit = description ? description->fields[f].unit : specs[f].unit;
        const std::string text = description ? description->fields[f].description : std::string();
        digests_[i].fields.push_back(fieldKey(specs[f].name, static_cast<int>(specs[f].type), unit, text));
      }
      result[names_[i]] = std::move(digests_[i]);
    }
    return result;
  }

 private:
  std::vector<std::string> names_;
  std::vector<std::vector<pj_drone::ardupilot::FieldSpec>> specs_;
  std::vector<std::optional<pj_drone::ardupilot::GroupDescription>> descriptions_;
  std::vector<TopicDigest> digests_;
};

class NewDigestSink : public pj_drone::ardupilot_new::TopicSink {
 public:
  size_t declareTopic(const pj_drone::ardupilot_new::TopicDecl& topic) override {
    TopicDigest digest;
    for (const auto& field : topic.fields) {
      digest.fields.push_back(fieldKey(field.name, static_cast<int>(field.type), field.unit, field.description));
    }
    digest.message_description = topic.description;
    names_.push_back(topic.name);
    digests_.push_back(std::move(digest));
    return digests_.size() - 1;
  }

  bool append(
      size_t topic, int64_t timestamp_ns, const pj_drone::ardupilot_new::SampleValue* values, size_t count) override {
    TopicDigest& digest = digests_[topic];
    digest.rows++;
    if (digest.rows == 1) {
      digest.first_difference_hint = rowText(timestamp_ns, values, count);
    }
    mix(digest.hash, &timestamp_ns, sizeof(timestamp_ns));
    for (size_t i = 0; i < count; i++) {
      mixValue(digest.hash, values[i]);
    }
    return true;
  }

  Digests take() {
    Digests result;
    for (size_t i = 0; i < names_.size(); i++) {
      result[names_[i]] = std::move(digests_[i]);
    }
    return result;
  }

 private:
  std::vector<std::string> names_;
  std::vector<TopicDigest> digests_;
};

inline Digests digestOld(const uint8_t* data, size_t size, bool hash_instance, bool gps_time) {
  pj_drone::ardupilot::ParserOptions options;
  options.load_files = false;
  options.hash_instance = hash_instance;
  options.apply_gps_time = gps_time;
  OldDigestSink sink;
  pj_drone::ardupilot::Parser parser(data, size, std::move(options), &sink);
  return sink.take();
}

inline Digests digestNew(const uint8_t* data, size_t size, bool hash_instance, bool gps_time) {
  using namespace pj_drone::ardupilot_new;
  const PrescanResult info = prescan({data, size});
  DecodeOptions options;
  options.hash_instance = hash_instance;
  options.use_gps_time = gps_time;
  NewDigestSink sink;
  decode({data, size}, info, options, sink);
  return sink.take();
}

/// Empty when the two deliveries are identical, else a list of the differences (at most 40).
inline std::string describeDifferences(const Digests& old_digests, const Digests& new_digests) {
  std::ostringstream out;
  int reported = 0;
  const auto report = [&](const std::string& line) {
    if (reported++ < 40) {
      out << line << "\n";
    }
  };
  for (const auto& [name, old_topic] : old_digests) {
    const auto it = new_digests.find(name);
    if (it == new_digests.end()) {
      report("missing in new: " + name);
      continue;
    }
    const TopicDigest& new_topic = it->second;
    if (old_topic.fields.size() != new_topic.fields.size()) {
      report("field count differs: " + name);
    } else {
      for (size_t i = 0; i < old_topic.fields.size(); i++) {
        if (old_topic.fields[i] != new_topic.fields[i]) {
          report(
              "field differs: " + name + " #" + std::to_string(i) + " old=" + old_topic.fields[i] +
              " new=" + new_topic.fields[i]);
        }
      }
    }
    if (old_topic.message_description != new_topic.message_description) {
      report("message description differs: " + name);
    }
    if (old_topic.rows != new_topic.rows) {
      report(
          "row count differs: " + name + " old=" + std::to_string(old_topic.rows) +
          " new=" + std::to_string(new_topic.rows));
    } else if (old_topic.hash != new_topic.hash) {
      report(
          "values differ: " + name + "\n    old first row: " + old_topic.first_difference_hint +
          "\n    new first row: " + new_topic.first_difference_hint);
    }
  }
  for (const auto& [name, unused] : new_digests) {
    if (old_digests.find(name) == old_digests.end()) {
      report("extra in new: " + name);
    }
  }
  return out.str();
}

/// What the new collectors gather from one walk, with the times and mode names applied as a host would.
struct Collected {
  pj_drone::ardupilot_new::Status status = pj_drone::ardupilot_new::Status::kOk;
  pj_drone::ardupilot_new::VehicleInfo vehicle;
  std::optional<int64_t> gps_offset_ns;
  std::vector<pj_drone::ardupilot_new::Parameter> parameters;
  std::vector<pj_drone::ardupilot_new::EmbeddedFile> files;
  std::vector<pj_drone::ardupilot_new::LogMessage> messages;
  std::vector<pj_drone::ardupilot_new::ArmChange> arm_changes;
  std::vector<pj_drone::ardupilot_new::ModeChange> mode_changes;
};

/// Walks the log once with every collector. `gps_time` shifts the times by the GPS offset when the log has one.
inline Collected collectAll(const uint8_t* data, size_t size, bool gps_time) {
  using namespace pj_drone::ardupilot_new;
  VehicleCollector vehicle;
  GpsOffsetCollector gps;
  ParameterCollector parameters;
  FileCollector files;
  MessageCollector messages;
  ArmCollector arm;
  ModeCollector modes;
  Collected got;
  got.status = walk({data, size}, {&vehicle, &gps, &parameters, &files, &messages, &arm, &modes}).status;
  got.vehicle = vehicle.info();
  got.gps_offset_ns = gps.offset();
  const int64_t offset = gps_time ? got.gps_offset_ns.value_or(0) : 0;
  const ModeOverrides no_overrides;
  got.parameters = parameters.take();
  got.files = files.take();
  got.messages = messages.take(offset);
  got.arm_changes = arm.take(offset);
  got.mode_changes = modes.take(offset, resolveModeOverride(no_overrides, got.vehicle));
  return got;
}

/// The old Parser's and the new collectors' parameters, files, MSG, ARM and MODE rows, compared one by one. Empty when
/// they are the same.
inline std::string describeCollectedDifferences(const uint8_t* data, size_t size, bool gps_time) {
  namespace old_ap = pj_drone::ardupilot;
  namespace new_ap = pj_drone::ardupilot_new;
  std::ostringstream out;

  old_ap::ParserOptions old_options;
  old_options.load_files = true;
  old_options.apply_gps_time = gps_time;
  const old_ap::Parser parser(data, size, std::move(old_options), nullptr);

  const Collected got = collectAll(data, size, gps_time);

  const auto expect_size = [&](const char* what, size_t a, size_t b) {
    if (a != b) {
      out << what << " count: old=" << a << " new=" << b << "\n";
      return false;
    }
    return true;
  };

  if (expect_size("parameters", parser.parameters().size(), got.parameters.size())) {
    for (size_t i = 0; i < got.parameters.size(); i++) {
      const auto& a = parser.parameters()[i];
      const auto& b = got.parameters[i];
      if (a.name != b.name || a.value != b.value) {
        out << "parameter #" << i << ": " << a.name << "=" << a.value << " vs " << b.name << "=" << b.value << "\n";
      }
    }
  }
  if (expect_size("messages", parser.logMessages().size(), got.messages.size())) {
    for (size_t i = 0; i < got.messages.size(); i++) {
      const auto& a = parser.logMessages()[i];
      const auto& b = got.messages[i];
      if (a.timestamp_ns != b.timestamp_ns || a.message != b.message || a.severity != b.severity) {
        out << "message #" << i << " differs\n";
      }
    }
  }
  if (expect_size("arm changes", parser.armChanges().size(), got.arm_changes.size())) {
    for (size_t i = 0; i < got.arm_changes.size(); i++) {
      const auto& a = parser.armChanges()[i];
      const auto& b = got.arm_changes[i];
      if (a.timestamp_ns != b.timestamp_ns || a.armed != b.armed || a.checks != b.checks || a.forced != b.forced ||
          a.method != b.method) {
        out << "arm change #" << i << " differs\n";
      }
    }
  }
  if (expect_size("mode changes", parser.modeChanges().size(), got.mode_changes.size())) {
    for (size_t i = 0; i < got.mode_changes.size(); i++) {
      const auto& a = parser.modeChanges()[i];
      const auto& b = got.mode_changes[i];
      if (a.timestamp_ns != b.timestamp_ns || a.mode != b.mode || a.reason != b.reason || a.name != b.name) {
        out << "mode change #" << i << " differs: old=" << a.name << " new=" << b.name << "\n";
      }
    }
  }
  if (expect_size("files", parser.embeddedFiles().size(), got.files.size())) {
    for (size_t i = 0; i < got.files.size(); i++) {
      const auto& a = parser.embeddedFiles()[i];
      const auto& b = got.files[i];
      if (a.name != b.name || a.raw_name != b.raw_name || a.size != b.size || a.estimated_size != b.estimated_size ||
          a.covered_bytes != b.covered_bytes || a.gap_bytes != b.gap_bytes || a.overlap_bytes != b.overlap_bytes ||
          a.sha256 != b.sha256 || a.chunks.size() != b.chunks.size()) {
        out << "file #" << i << " (" << a.name << ") differs\n";
      }
    }
  }

  // The two cores have a VehicleType of their own: compare them by name.
  if (std::string(old_ap::vehicleName(parser.vehicle().type)) != new_ap::vehicleName(got.vehicle.type)) {
    out << "vehicle differs\n";
  }
  return out.str();
}

}  // namespace compare_support
