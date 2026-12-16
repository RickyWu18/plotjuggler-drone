// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/common/schema.hpp"

#include <utility>

#include "pj_drone_core/ardupilot_new/common/le.hpp"

namespace pj_drone::ardupilot_new {

namespace {

constexpr size_t kMaxFields = 16;      // the format string of a FMT row holds at most 16 characters
constexpr char kInstanceUnitId = '#';  // FMTU unit id ArduPilot gives a message's instance column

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

size_t formatByteSize(char fmt) {
  switch (fmt) {
    case 'Q':
    case 'q':
    case 'd':
      return 8;
    case 'f':
    case 'I':
    case 'i':
    case 'L':
    case 'e':
    case 'E':
    case 'n':
      return 4;
    case 'H':
    case 'h':
    case 'c':
    case 'C':
    case 'g':
      return 2;
    case 'B':
    case 'M':
    case 'b':
      return 1;
    case 'N':
      return 16;
    case 'Z':
    case 'a':
      return 64;
    default:
      return 0;
  }
}

ValueType formatNativeType(char fmt) {
  switch (fmt) {
    case 'Q':
      return ValueType::kUint64;
    case 'q':
      return ValueType::kInt64;
    case 'd':
      return ValueType::kFloat64;
    case 'f':
    case 'g':
      return ValueType::kFloat32;
    case 'I':
    case 'E':
      return ValueType::kUint32;
    case 'i':
    case 'L':
    case 'e':
      return ValueType::kInt32;
    case 'H':
    case 'C':
      return ValueType::kUint16;
    case 'h':
    case 'c':
      return ValueType::kInt16;
    case 'B':
    case 'M':
      return ValueType::kUint8;
    case 'b':
      return ValueType::kInt8;
    case 'n':
    case 'N':
    case 'Z':
      return ValueType::kString;
    default:
      return ValueType::kFloat64;
  }
}

bool formatIsString(char fmt) {
  return fmt == 'n' || fmt == 'N' || fmt == 'Z';
}

bool formatIsArray(char fmt) {
  return fmt == 'a';
}

bool formatIsNumber(char fmt) {
  return formatByteSize(fmt) != 0 && !formatIsString(fmt) && !formatIsArray(fmt);
}

bool formatIsByte(char fmt) {
  return fmt == 'b' || formatIsUnsignedByte(fmt);
}

bool formatIsUnsignedByte(char fmt) {
  return fmt == 'B' || fmt == 'M';
}

double formatImplicitScale(char fmt) {
  switch (fmt) {
    case 'c':
    case 'C':
      return 1e-2;
    case 'e':
    case 'E':
      return 1e-4;
    case 'L':
      return 1e-7;
    default:
      return 1.0;
  }
}

void FieldSchema::setScale(double new_scale) {
  scale = new_scale;
  type = isString() ? ValueType::kString : (scaled() ? ValueType::kFloat64 : formatNativeType(fmt));
}

int MessageSchema::findField(std::string_view field_name) const {
  for (size_t i = 0; i < fields.size(); i++) {
    if (fields[i].name == field_name) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

int MessageSchema::findField(std::string_view field_name, bool (*accepts)(char fmt)) const {
  for (size_t i = 0; i < fields.size(); i++) {
    if (fields[i].name == field_name && accepts(fields[i].fmt)) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

int MessageSchema::findField(std::string_view field_name, ValueType native) const {
  for (size_t i = 0; i < fields.size(); i++) {
    const char fmt = fields[i].fmt;
    if (fields[i].name == field_name && formatByteSize(fmt) != 0 && formatNativeType(fmt) == native) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

bool MessageSchema::sameDefinition(const MessageSchema& other) const {
  if (length != other.length || name != other.name || fields.size() != other.fields.size()) {
    return false;
  }
  for (size_t i = 0; i < fields.size(); i++) {
    if (fields[i].fmt != other.fields[i].fmt || fields[i].name != other.fields[i].name) {
      return false;
    }
  }
  return true;
}

void MessageSchema::chooseInstanceField() {
  instance_field = -1;
  for (size_t i = 0; i < fields.size(); i++) {
    const FieldSchema& f = fields[i];
    const bool is_instance_label = f.name == "I" || f.name == "Instance" || f.name == "Inst";
    if ((f.unit_id == kInstanceUnitId || is_instance_label) && formatIsUnsignedByte(f.fmt)) {
      instance_field = static_cast<int>(i);
      return;
    }
  }
}

MessageSchema schemaFromFmt(const uint8_t* fmt_payload) {
  MessageSchema schema;
  schema.id = fmt_payload[0];
  schema.length = fmt_payload[1];
  schema.name = std::string(detail::readText(fmt_payload + 2, 4));

  const char* format = reinterpret_cast<const char*>(fmt_payload + 6);
  const std::vector<std::string> labels = splitLabels(reinterpret_cast<const char*>(fmt_payload + 22), 64);

  uint16_t offset = 0;
  for (size_t i = 0; i < kMaxFields && format[i] != '\0'; i++) {
    FieldSchema field;
    field.fmt = format[i];
    field.size = static_cast<uint8_t>(formatByteSize(field.fmt));
    field.offset = offset;
    if (i < labels.size()) {
      field.name = labels[i];
    }
    if (field.fmt == 'Q' && field.name == "TimeUS") {
      schema.time_field = static_cast<int>(i);
    }
    offset = static_cast<uint16_t>(offset + field.size);
    schema.fields.push_back(std::move(field));
  }
  schema.payload_size = offset;
  return schema;
}

}  // namespace pj_drone::ardupilot_new
