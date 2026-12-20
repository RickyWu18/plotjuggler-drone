// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "pj_drone_core/ardupilot_new/walk/format.hpp"

namespace pj_drone::ardupilot_new {

/// One column of a message, as its FMT row defines it.
struct FieldLayout {
  std::string name;
  const FormatInfo* format = nullptr;  // never null in a layout the walk built
  uint16_t offset = 0;                 // byte offset inside the payload
  uint8_t size = 0;
};

/// One message type, as its FMT row defines it. Fixed once the FMT row is read: units, scales, rows and the instance
/// column are not part of it (prescan() learns those, see PrescanResult).
struct MessageLayout {
  uint8_t id = 0;
  uint8_t length = 0;  // bytes of a whole packet, header included
  std::string name;
  std::vector<FieldLayout> fields;
  uint16_t payload_size = 0;  // sum of the fields' sizes
  int time_field = -1;        // index of the "TimeUS" 'Q' field; -1 when the message has none

  /// Index of the field called `field_name`; -1 when there is none.
  int findField(std::string_view field_name) const;
  /// True when `other` has the same length, name and fields (names and formats).
  bool sameDefinition(const MessageLayout& other) const;
};

/// The payload of a FMT row: type(1) length(1) name(4) format(16) labels(64).
constexpr size_t kFmtPayloadLen = 86;

/// The layout a FMT row defines; nullopt when its format string holds a character the log format does not define (the
/// offsets of the fields after it would be unknown).
std::optional<MessageLayout> layoutFromFmt(const uint8_t* fmt_payload);

}  // namespace pj_drone::ardupilot_new
