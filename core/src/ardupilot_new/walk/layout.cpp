// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/walk/layout.hpp"

#include <utility>

#include "pj_drone_core/ardupilot_new/walk/le.hpp"

namespace pj_drone::ardupilot_new {

namespace {

constexpr size_t kMaxFields = 16;  // the format string of a FMT row holds at most 16 characters

std::vector<std::string> splitLabels(const char* buf, size_t len) {
  std::vector<std::string> result;
  std::string token;
  for (size_t i = 0; i < len && buf[i] != '\0'; i++) {
    if (buf[i] == ',') {
      result.push_back(token);
      token.clear();
    } else {
      token += buf[i];
    }
  }
  if (!token.empty()) {
    result.push_back(token);
  }
  return result;
}

}  // namespace

int MessageLayout::findField(std::string_view field_name) const {
  for (size_t i = 0; i < fields.size(); i++) {
    if (fields[i].name == field_name) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

bool MessageLayout::sameDefinition(const MessageLayout& other) const {
  if (length != other.length || name != other.name || fields.size() != other.fields.size()) {
    return false;
  }
  for (size_t i = 0; i < fields.size(); i++) {
    if (fields[i].format != other.fields[i].format || fields[i].name != other.fields[i].name) {
      return false;
    }
  }
  return true;
}

std::optional<MessageLayout> layoutFromFmt(const uint8_t* fmt_payload) {
  MessageLayout layout;
  layout.id = fmt_payload[0];
  layout.length = fmt_payload[1];
  layout.name = std::string(detail::readText(fmt_payload + 2, 4));

  const char* format = reinterpret_cast<const char*>(fmt_payload + 6);
  const std::vector<std::string> labels = splitLabels(reinterpret_cast<const char*>(fmt_payload + 22), 64);

  uint16_t offset = 0;
  for (size_t i = 0; i < kMaxFields && format[i] != '\0'; i++) {
    FieldLayout field;
    field.format = formatInfo(format[i]);
    if (field.format == nullptr) {
      return std::nullopt;
    }
    field.size = field.format->size;
    field.offset = offset;
    if (i < labels.size()) {
      field.name = labels[i];
    }
    if (field.format->native == ValueType::kUint64 && field.name == "TimeUS") {  // 'Q', the only uint64
      layout.time_field = static_cast<int>(i);
    }
    offset = static_cast<uint16_t>(offset + field.size);
    layout.fields.push_back(std::move(field));
  }
  layout.payload_size = offset;
  return layout;
}

}  // namespace pj_drone::ardupilot_new
