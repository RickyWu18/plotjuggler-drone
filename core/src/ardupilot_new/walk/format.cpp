// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/walk/format.hpp"

#include <array>
#include <cstddef>

namespace pj_drone::ardupilot_new {

namespace {

constexpr FieldKind kNum = FieldKind::kNumber;
constexpr FieldKind kStr = FieldKind::kString;

// The format characters of AP_Logger (libraries/AP_Logger/LogStructure.h).
constexpr FormatInfo kFormats[] = {
    {'b', 1, kNum, ValueType::kInt8, false, 1.0},
    {'B', 1, kNum, ValueType::kUint8, false, 1.0},
    {'M', 1, kNum, ValueType::kUint8, false, 1.0},
    {'h', 2, kNum, ValueType::kInt16, false, 1.0},
    {'H', 2, kNum, ValueType::kUint16, false, 1.0},
    {'c', 2, kNum, ValueType::kInt16, false, 1e-2},
    {'C', 2, kNum, ValueType::kUint16, false, 1e-2},
    {'g', 2, kNum, ValueType::kFloat32, true, 1.0},
    {'i', 4, kNum, ValueType::kInt32, false, 1.0},
    {'I', 4, kNum, ValueType::kUint32, false, 1.0},
    {'e', 4, kNum, ValueType::kInt32, false, 1e-4},
    {'E', 4, kNum, ValueType::kUint32, false, 1e-4},
    {'L', 4, kNum, ValueType::kInt32, false, 1e-7},
    {'f', 4, kNum, ValueType::kFloat32, false, 1.0},
    {'q', 8, kNum, ValueType::kInt64, false, 1.0},
    {'Q', 8, kNum, ValueType::kUint64, false, 1.0},
    {'d', 8, kNum, ValueType::kFloat64, false, 1.0},
    {'n', 4, kStr, ValueType::kString, false, 1.0},
    {'N', 16, kStr, ValueType::kString, false, 1.0},
    {'Z', 64, kStr, ValueType::kString, false, 1.0},
    {'a', 64, FieldKind::kArray, ValueType::kInt16, false, 1.0},
};

constexpr std::array<int8_t, 256> kIndex = [] {
  std::array<int8_t, 256> index{};
  for (int8_t& entry : index) {
    entry = -1;
  }
  for (size_t i = 0; i < sizeof(kFormats) / sizeof(kFormats[0]); i++) {
    index[static_cast<unsigned char>(kFormats[i].fmt)] = static_cast<int8_t>(i);
  }
  return index;
}();

}  // namespace

const FormatInfo* formatInfo(char fmt) {
  const int8_t i = kIndex[static_cast<unsigned char>(fmt)];
  return i < 0 ? nullptr : &kFormats[i];
}

}  // namespace pj_drone::ardupilot_new
