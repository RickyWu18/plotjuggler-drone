// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "pj_drone_core/ardupilot/walk/format.hpp"

namespace pj_drone::ardupilot {

struct FieldLayout {
  std::string name;
  const FormatInfo* format = nullptr;
  uint16_t offset = 0;
  uint8_t size = 0;
};

// Units, scales and the instance column live in PrescanResult: they are only known after the whole log is read.
struct MessageLayout {
  uint8_t id = 0;
  uint8_t length = 0;  // header included
  std::string name;
  std::vector<FieldLayout> fields;
  uint16_t payload_size = 0;
  int time_field = -1;

  int findField(std::string_view field_name) const;
  bool sameDefinition(const MessageLayout& other) const;
};

// type(1) length(1) name(4) format(16) labels(64)
constexpr size_t kFmtPayloadLen = 86;

// The format string of a FMT row holds at most 16 characters, so no message has more fields (or FMTU columns).
constexpr size_t kMaxFmtFields = 16;

// nullopt on an unknown format character: the offsets of the fields after it would be unknown.
std::optional<MessageLayout> layoutFromFmt(const uint8_t* fmt_payload);

}  // namespace pj_drone::ardupilot
