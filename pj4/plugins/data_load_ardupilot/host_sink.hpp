// SPDX-License-Identifier: MIT

#pragma once

#include <algorithm>
#include <pj_base/sdk/data_source_patterns.hpp>
#include <pj_base/sdk/metadata_document.hpp>
#include <string>
#include <variant>
#include <vector>

#include "pj_drone_core/ardupilot/log_metadata.hpp"
#include "pj_drone_core/ardupilot/sample_sink.hpp"

namespace ardupilot_detail {

namespace ap = pj_drone::ardupilot;

/// The host takes at most 4 KiB per metadata document; a longer text is cut at a character boundary well below that
/// (JSON escaping can still grow it).
inline std::string clipDescription(const std::string& text) {
  constexpr size_t kMaxBytes = 2000;
  if (text.size() <= kMaxBytes) {
    return text;
  }
  size_t end = kMaxBytes;
  while (end > 0 && (static_cast<unsigned char>(text[end]) & 0xC0) == 0x80) {
    --end;  // do not stop inside a UTF-8 sequence
  }
  return text.substr(0, end);
}

inline std::string descriptionDocument(const std::string& text) {
  return PJ::sdk::MetadataDocumentBuilder().description(clipDescription(text)).build();
}

/// A field's tooltip document; a key with no value is left out.
inline std::string fieldDocument(const std::string& description, const std::string& unit) {
  PJ::sdk::MetadataDocumentBuilder builder;
  if (!description.empty()) {
    builder.description(clipDescription(description));
  }
  if (!unit.empty()) {
    builder.unit(unit);
  }
  return builder.build();
}

inline PJ::PrimitiveType toPrimitive(ap::ValueType type) {
  switch (type) {
    case ap::ValueType::kInt8:
      return PJ::PrimitiveType::kInt8;
    case ap::ValueType::kUint8:
      return PJ::PrimitiveType::kUint8;
    case ap::ValueType::kInt16:
      return PJ::PrimitiveType::kInt16;
    case ap::ValueType::kUint16:
      return PJ::PrimitiveType::kUint16;
    case ap::ValueType::kInt32:
      return PJ::PrimitiveType::kInt32;
    case ap::ValueType::kUint32:
      return PJ::PrimitiveType::kUint32;
    case ap::ValueType::kInt64:
      return PJ::PrimitiveType::kInt64;
    case ap::ValueType::kUint64:
      return PJ::PrimitiveType::kUint64;
    case ap::ValueType::kFloat32:
      return PJ::PrimitiveType::kFloat32;
    case ap::ValueType::kFloat64:
      return PJ::PrimitiveType::kFloat64;
    case ap::ValueType::kString:
      return PJ::PrimitiveType::kString;
  }
  return PJ::PrimitiveType::kFloat64;
}

inline PJ::sdk::ValueRef toValueRef(const ap::SampleValue& value) {
  return std::visit([](auto v) -> PJ::sdk::ValueRef { return v; }, value);
}

/// Writes the parser's groups to the host datastore: one topic per group, one pre-registered field per column,
/// rows appended by handle.
class HostSink : public ap::SampleSink {
 public:
  explicit HostSink(const PJ::sdk::SourceWriteHostView& host) : host_(host) {}

  size_t declareGroup(const std::string& name, const std::vector<ap::FieldSpec>& fields) override {
    // A topic or field the host rejects only drops that group or column; the rest of the log still imports.
    Group group;
    group.name = name;
    group.field_count = fields.size();
    auto topic = host_.ensureTopic(name);
    if (topic) {
      group.topic = *topic;
      for (size_t i = 0; i < fields.size(); ++i) {
        auto handle = host_.ensureField(*topic, fields[i].name, toPrimitive(fields[i].type));
        if (!handle) {
          continue;
        }
        // A repeated FMT label with the same type resolves to the same field; appendBoundRecord rejects a record
        // that binds one field twice, so keep only the first column.
        auto same_field = [&](const PJ::sdk::FieldHandle& other) { return other.id == handle->id; };
        if (std::none_of(group.handles.begin(), group.handles.end(), same_field)) {
          group.columns.push_back(i);
          group.handles.push_back(*handle);
          group.field_names.push_back(fields[i].name);
          group.log_units.push_back(fields[i].unit);
        }
      }
    }
    groups_.push_back(std::move(group));
    return groups_.size() - 1;
  }

  bool append(size_t group_id, int64_t timestamp_ns, const ap::SampleValue* values, size_t count) override {
    if (!error_.empty()) {
      return false;
    }
    if (group_id >= groups_.size()) {
      fail("internal error: unknown group id");
      return false;
    }
    const Group& group = groups_[group_id];
    if (group.field_count != count) {
      fail("internal error: group/field mismatch");
      return false;
    }
    if (group.handles.empty()) {
      return true;  // nothing of this group could be registered
    }
    row_.clear();
    for (size_t i = 0; i < group.handles.size(); ++i) {
      row_.push_back({.field = group.handles[i], .value = toValueRef(values[group.columns[i]])});
    }
    auto status = host_.appendBoundRecord(
        group.topic, PJ::Timestamp{timestamp_ns}, PJ::Span<const PJ::sdk::BoundFieldValue>(row_.data(), row_.size()));
    if (!status) {
      fail(status.error());
      return false;
    }
    return true;
  }

  const std::string& error() const {
    return error_;
  }

  /// Attaches the descriptions of `metadata` to the topics and fields written so far. A message or field the metadata
  /// does not know is left alone. Returns why the host refused a document (the first refusal stops the pass), or an
  /// empty string; a host without metadata support is not an error.
  std::string describe(const ap::LogMetadata& metadata) const {
    if (!host_.supportsTopicMetadata() || !host_.supportsFieldMetadata()) {
      return {};
    }
    for (const Group& group : groups_) {
      const ap::MessageMetadata* message = ap::findMessageMetadata(metadata, group.name);
      if (message == nullptr || group.handles.empty()) {
        continue;
      }
      const ap::MessageMetadata& doc = *message;
      if (!doc.description.empty()) {
        if (auto status = host_.setTopicMetadata(group.topic, descriptionDocument(doc.description)); !status) {
          return status.error();
        }
      }
      for (size_t i = 0; i < group.handles.size(); ++i) {
        const auto field = doc.fields.find(group.field_names[i]);
        if (field == doc.fields.end()) {
          continue;
        }
        // The unit the log declares wins: it is the one this file's values are in. The metadata's fills the gaps.
        const std::string& unit = group.log_units[i].empty() ? field->second.unit : group.log_units[i];
        if (field->second.description.empty() && unit.empty()) {
          continue;
        }
        if (auto status = host_.setFieldMetadata(group.handles[i], fieldDocument(field->second.description, unit));
            !status) {
          return status.error();
        }
      }
    }
    return {};
  }

 private:
  struct Group {
    std::string name;  // as declared by the parser, "GPS/0" for an instance of message GPS
    PJ::sdk::TopicHandle topic{};
    std::vector<PJ::sdk::FieldHandle> handles;  // only the columns the host accepted
    std::vector<size_t> columns;                // handles[i] is fed from values[columns[i]]
    std::vector<std::string> field_names;       // handles[i] is the field the log calls field_names[i]
    std::vector<std::string> log_units;         // the unit the log gives handles[i]; empty when it gives none
    size_t field_count = 0;                     // columns the parser declared
  };

  void fail(std::string message) {
    if (error_.empty()) {
      error_ = std::move(message);
    }
  }

  const PJ::sdk::SourceWriteHostView& host_;
  std::vector<Group> groups_;
  std::vector<PJ::sdk::BoundFieldValue> row_;
  std::string error_;
};

}  // namespace ardupilot_detail
