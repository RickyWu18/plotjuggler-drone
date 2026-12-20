// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>

namespace pj_drone::ardupilot_new {

/// The native type of a field's value. A field with a unit multiplier other than 1 is delivered as kFloat64.
enum class ValueType { kInt8, kUint8, kInt16, kUint16, kInt32, kUint32, kInt64, kUint64, kFloat32, kFloat64, kString };

/// What a field of a format character holds.
enum class FieldKind : uint8_t {
  kNumber,
  kString,  // 'n' 'N' 'Z': zero-padded text
  kArray,   // 'a': int16[32], never delivered
};

/// Everything the log format says about one format character of a FMT row. Every question about a format character is
/// answered from this one table; no other file compares format characters.
struct FormatInfo {
  char fmt;
  uint8_t size;  // bytes in the payload
  FieldKind kind;
  ValueType native;  // the type the bytes hold: kString for strings; for 'g' (half float) kFloat32; kInt16 for 'a'
  bool half;         // 'g': an IEEE 754 half that reads as a float
  double
      implicit_scale;  // the multiplier the format implies when FMTU gives none: 'c' 'C' 1e-2, 'e' 'E' 1e-4, 'L' 1e-7
};

/// The format character's entry; nullptr for a character the log format does not define.
const FormatInfo* formatInfo(char fmt);

}  // namespace pj_drone::ardupilot_new
