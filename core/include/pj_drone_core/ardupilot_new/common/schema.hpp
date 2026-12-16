// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "pj_drone_core/ardupilot_new/common/types.hpp"

namespace pj_drone::ardupilot_new {

// ---- Format characters ----------------------------------------------------------------------------------------------
// Every question about what a format character means is answered here, so no other file compares them literally.

/// Byte size of one format character; 0 for a character the log format does not define.
size_t formatByteSize(char fmt);
/// The native type of a format character (kString for 'n' 'N' 'Z'; kFloat64 for characters without one).
ValueType formatNativeType(char fmt);
bool formatIsString(char fmt);  // 'n' 'N' 'Z'
bool formatIsArray(char fmt);   // 'a': never delivered
/// A number: a format the log defines that is neither a string nor an array.
bool formatIsNumber(char fmt);
/// A one-byte integer: 'B' and 'M' (unsigned, 'M' is a flight mode) or 'b' (signed).
bool formatIsByte(char fmt);
/// 'B' or 'M': the formats of an enum / index column such as an instance or a mode.
bool formatIsUnsignedByte(char fmt);
/// The scale the log format implies when FMTU gives no multiplier: 'c' 'C' 1e-2, 'e' 'E' 1e-4, 'L' 1e-7, else 1.
double formatImplicitScale(char fmt);

// ---- Schema ---------------------------------------------------------------------------------------------------------

/// One column of a log message, as the prescan resolved it. Final once prescan() has returned.
struct FieldSchema {
  std::string name;
  char fmt = 0;
  uint16_t offset = 0;  // byte offset inside the payload
  uint8_t size = 0;
  char unit_id = '?';                    // FMTU unit id; '?' when the log gives none
  char mult_id = '?';                    // FMTU multiplier id; '?' when the log gives none
  std::string unit;                      // resolved through UNIT; empty when the log gives none
  double scale = 1.0;                    // see setScale()
  ValueType type = ValueType::kFloat64;  // as delivered; kept consistent with `fmt` and `scale` by setScale()

  bool isString() const {
    return formatIsString(fmt);
  }
  bool isArray() const {
    return formatIsArray(fmt);
  }
  bool scaled() const {
    return scale != 1.0;
  }

  /// Sets the scale and with it the delivered type: a string stays kString, a scaled number is kFloat64, anything
  /// else keeps its native type.
  void setScale(double new_scale);
};

/// What a message is for. Anything but kData describes the log itself and never becomes a topic.
enum class MessageRole { kData, kUnit, kMult, kFmtu, kFile };

/// One message type of the log: its FMT definition plus what the prescan learned about its rows.
struct MessageSchema {
  uint8_t id = 0;
  uint8_t length = 0;  // bytes of a whole packet, header included
  std::string name;
  MessageRole role = MessageRole::kData;
  std::vector<FieldSchema> fields;
  uint16_t payload_size = 0;       // sum of the fields' sizes
  int time_field = -1;             // index of the "TimeUS" 'Q' field; -1 when the message has none
  int instance_field = -1;         // index of the instance column; -1 for a message without instances
  std::vector<uint8_t> instances;  // instance values seen, ascending; empty without an instance column

  uint64_t count = 0;         // rows
  int64_t first_time_ns = 0;  // boot clock; meaningful when time_field >= 0 and count > 0
  int64_t last_time_ns = 0;

  /// Index of the field called `field_name`; -1 when there is none.
  int findField(std::string_view field_name) const;
  /// The same, but only a field whose format character `accepts` (one of the formatIs...() predicates).
  int findField(std::string_view field_name, bool (*accepts)(char fmt)) const;
  /// The same, but only a field whose format character the log defines and whose native type is `native`.
  int findField(std::string_view field_name, ValueType native) const;

  /// True when `other` has the same length, name and fields (names and formats): the same FMT definition.
  bool sameDefinition(const MessageSchema& other) const;

  /// Picks the instance column: the first one-byte-enum field FMTU gives the "#" unit id, or else named "I",
  /// "Instance" or "Inst". The label is only a fallback for logs whose FMTU has not come yet. Call it once the units
  /// are as known as they will be for the decision; it sets `instance_field` (-1 when there is none).
  void chooseInstanceField();
};

/// The layout of the payload of a FMT row: type(1) length(1) name(4) format(16) labels(64).
constexpr size_t kFmtPayloadLen = 86;

/// Builds the schema a FMT row defines (fields, offsets, time column). The role stays kData and the units unresolved.
MessageSchema schemaFromFmt(const uint8_t* fmt_payload);

}  // namespace pj_drone::ardupilot_new
