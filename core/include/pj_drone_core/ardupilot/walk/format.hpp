// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>

namespace pj_drone::ardupilot {

enum class ValueType { kInt8, kUint8, kInt16, kUint16, kInt32, kUint32, kInt64, kUint64, kFloat32, kFloat64, kString };

enum class FieldKind : uint8_t {
  kNumber,
  kString,
  kArray,  // 'a': never delivered
};

// The only place that interprets format characters; everything else asks this table.
struct FormatInfo {
  char fmt;
  uint8_t size;
  FieldKind kind;
  ValueType native;
  bool half;              // 'g' is stored as an IEEE 754 half
  double implicit_scale;  // applies when FMTU gives no multiplier
};

const FormatInfo* formatInfo(char fmt);

}  // namespace pj_drone::ardupilot
