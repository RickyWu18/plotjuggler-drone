// SPDX-License-Identifier: MIT

#include "host_topic_sink.hpp"

#include <algorithm>
#include <pj_base/sdk/metadata_document.hpp>
#include <utility>

namespace ardupilot_detail {

namespace ap = pj_drone::ardupilot;

namespace {

constexpr size_t kHostDocumentLimit = 4096;
constexpr size_t kMaxDescriptionBytes = 2000;
// Leaves room for the JSON wrapper and escaping, which can grow the text.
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

}  // namespace

size_t HostTopicSink::declareTopic(const ap::TopicDecl& decl) {
  // A rejected topic or field drops only itself, so the rest of the log still imports.
  PJ::sdk::TopicHandle handle{};
  std::vector<PJ::sdk::FieldHandle> fields;
  std::vector<size_t> columns;
  std::vector<BatchColumn> batch_columns;
  if (auto topic = host_.ensureTopic(decl.name)) {
    handle = *topic;
    for (size_t i = 0; i < decl.fields.size(); ++i) {
      const ap::TopicField& decl_field = decl.fields[i];
      auto field = host_.ensureField(handle, decl_field.name, toPrimitive(decl_field.type));
      if (!field) {
        continue;
      }
      // A repeated FMT label maps to the same field; only its first column feeds it.
      auto same_field = [&](const PJ::sdk::FieldHandle& other) { return other.id == field->id; };
      if (std::none_of(fields.begin(), fields.end(), same_field)) {
        columns.push_back(i);
        fields.push_back(*field);
        batch_columns.push_back({decl_field.name, decl_field.type});
      }
    }
  }
  topics_.push_back(
      Topic{
          .handle = handle,
          .fields = std::move(fields),
          .columns = std::move(columns),
          .column_count = decl.fields.size(),
          .batch = ArrowBatch(std::move(batch_columns), kBatchRows)});
  describe(topics_.back(), decl);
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
  Topic& topic = topics_[topic_id];
  if (topic.column_count != count) {
    fail("internal error: topic/field mismatch");
    return false;
  }
  if (topic.fields.empty()) {
    return true;
  }
  return !topic.batch.addRow(timestamp_ns, values, topic.columns) || flush(topic);
}

bool HostTopicSink::flush(Topic& topic) {
  if (topic.batch.empty()) {
    return true;
  }
  auto status = host_.appendArrowStream(topic.handle, topic.batch.takeStream(), ArrowBatch::kTimestampColumn);
  if (!status) {
    fail(status.error());
    return false;
  }
  return true;
}

bool HostTopicSink::finish() {
  if (!error_.empty()) {
    return false;
  }
  for (Topic& topic : topics_) {
    if (!flush(topic)) {
      return false;
    }
  }
  return true;
}

void HostTopicSink::fail(std::string message) {
  if (error_.empty()) {
    error_ = std::move(message);
  }
}

}  // namespace ardupilot_detail
