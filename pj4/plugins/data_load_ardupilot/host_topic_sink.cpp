// SPDX-License-Identifier: MIT

#include "host_topic_sink.hpp"

#include <algorithm>
#include <pj_base/sdk/metadata_document.hpp>
#include <utility>
#include <variant>

namespace ardupilot_detail {

namespace ap = pj_drone::ardupilot_new;

namespace {

constexpr size_t kHostDocumentLimit = 4096;  // bytes the host takes per metadata document
constexpr size_t kMaxDescriptionBytes = 2000;
// The margin is for the JSON around the text and for escaping, which can grow it.
static_assert(kMaxDescriptionBytes <= kHostDocumentLimit / 2);

std::string clipDescription(const std::string& text) {
  if (text.size() <= kMaxDescriptionBytes) {
    return text;
  }
  size_t end = kMaxDescriptionBytes;
  while (end > 0 && (static_cast<unsigned char>(text[end]) & 0xC0) == 0x80) {
    --end;  // do not stop inside a UTF-8 sequence
  }
  return text.substr(0, end);
}

/// A topic's or field's tooltip document; a key with no value is left out.
std::string metadataDocument(const std::string& description, const std::string& unit) {
  PJ::sdk::MetadataDocumentBuilder builder;
  if (!description.empty()) {
    builder.description(clipDescription(description));
  }
  if (!unit.empty()) {
    builder.unit(unit);
  }
  return builder.build();
}

PJ::PrimitiveType toPrimitive(ap::ValueType type) {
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

PJ::sdk::ValueRef toValueRef(const ap::SampleValue& value) {
  return std::visit([](auto v) -> PJ::sdk::ValueRef { return v; }, value);
}

}  // namespace

size_t HostTopicSink::declareTopic(const ap::TopicDecl& decl) {
  // A topic or field the host rejects only drops that topic or column; the rest of the log still imports.
  Topic topic;
  topic.column_count = decl.fields.size();
  auto handle = host_.ensureTopic(decl.name);
  if (handle) {
    topic.handle = *handle;
    for (size_t i = 0; i < decl.fields.size(); ++i) {
      auto field = host_.ensureField(*handle, decl.fields[i].name, toPrimitive(decl.fields[i].type));
      if (!field) {
        continue;
      }
      // A repeated FMT label with the same type resolves to the same field; appendBoundRecord rejects a record that
      // binds one field twice, so keep only the first column.
      auto same_field = [&](const PJ::sdk::FieldHandle& other) { return other.id == field->id; };
      if (std::none_of(topic.fields.begin(), topic.fields.end(), same_field)) {
        topic.columns.push_back(i);
        topic.fields.push_back(*field);
      }
    }
    describe(topic, decl);
  }
  topics_.push_back(std::move(topic));
  return topics_.size() - 1;
}

void HostTopicSink::describe(const Topic& topic, const ap::TopicDecl& decl) {
  if (!describe_error_.empty() || topic.fields.empty() || !host_.supportsTopicMetadata() ||
      !host_.supportsFieldMetadata()) {
    return;
  }
  if (!decl.description.empty()) {
    if (auto status = host_.setTopicMetadata(topic.handle, metadataDocument(decl.description, {})); !status) {
      describe_error_ = status.error();
      return;
    }
  }
  for (size_t i = 0; i < topic.fields.size(); ++i) {
    const ap::TopicField& field = decl.fields[topic.columns[i]];
    if (field.description.empty() && field.unit.empty()) {
      continue;
    }
    if (auto status = host_.setFieldMetadata(topic.fields[i], metadataDocument(field.description, field.unit));
        !status) {
      describe_error_ = status.error();
      return;
    }
  }
}

bool HostTopicSink::append(size_t topic_id, int64_t timestamp_ns, const ap::SampleValue* values, size_t count) {
  if (!error_.empty()) {
    return false;
  }
  if (topic_id >= topics_.size()) {
    fail("internal error: unknown topic id");
    return false;
  }
  const Topic& topic = topics_[topic_id];
  if (topic.column_count != count) {
    fail("internal error: topic/field mismatch");
    return false;
  }
  if (topic.fields.empty()) {
    return true;  // nothing of this topic could be registered
  }
  row_.clear();
  for (size_t i = 0; i < topic.fields.size(); ++i) {
    row_.push_back({.field = topic.fields[i], .value = toValueRef(values[topic.columns[i]])});
  }
  auto status = host_.appendBoundRecord(
      topic.handle, PJ::Timestamp{timestamp_ns}, PJ::Span<const PJ::sdk::BoundFieldValue>(row_.data(), row_.size()));
  if (!status) {
    fail(status.error());
    return false;
  }
  return true;
}

void HostTopicSink::fail(std::string message) {
  if (error_.empty()) {
    error_ = std::move(message);
  }
}

}  // namespace ardupilot_detail
