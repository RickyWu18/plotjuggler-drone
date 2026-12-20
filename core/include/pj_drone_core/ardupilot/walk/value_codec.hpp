// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>
#include <string_view>
#include <variant>

#include "pj_drone_core/ardupilot/walk/format.hpp"
#include "pj_drone_core/ardupilot/walk/le.hpp"

namespace pj_drone::ardupilot {

// The string_view points into the log.
using SampleValue = std::variant<
    int8_t, uint8_t, int16_t, uint16_t, int32_t, uint32_t, int64_t, uint64_t, float, double, std::string_view>;

double float16ToDouble(uint16_t bits);

inline SampleValue readNative(const uint8_t* p, const FormatInfo& format) {
  switch (format.native) {
    case ValueType::kInt8:
      return detail::readLe<int8_t>(p);
    case ValueType::kUint8:
      return detail::readLe<uint8_t>(p);
    case ValueType::kInt16:
      return detail::readLe<int16_t>(p);
    case ValueType::kUint16:
      return detail::readLe<uint16_t>(p);
    case ValueType::kInt32:
      return detail::readLe<int32_t>(p);
    case ValueType::kUint32:
      return detail::readLe<uint32_t>(p);
    case ValueType::kInt64:
      return detail::readLe<int64_t>(p);
    case ValueType::kUint64:
      return detail::readLe<uint64_t>(p);
    case ValueType::kFloat32:
      return format.half ? static_cast<float>(float16ToDouble(detail::readLe<uint16_t>(p))) : detail::readLe<float>(p);
    case ValueType::kFloat64:
      return detail::readLe<double>(p);
    case ValueType::kString:
      break;
  }
  return std::string_view();
}

// Separate from readNative() and variant-free because the decode loop calls it for every value of the log.
inline double readNumber(const uint8_t* p, const FormatInfo& format) {
  switch (format.native) {
    case ValueType::kInt8:
      return static_cast<double>(detail::readLe<int8_t>(p));
    case ValueType::kUint8:
      return static_cast<double>(detail::readLe<uint8_t>(p));
    case ValueType::kInt16:
      return static_cast<double>(detail::readLe<int16_t>(p));
    case ValueType::kUint16:
      return static_cast<double>(detail::readLe<uint16_t>(p));
    case ValueType::kInt32:
      return static_cast<double>(detail::readLe<int32_t>(p));
    case ValueType::kUint32:
      return static_cast<double>(detail::readLe<uint32_t>(p));
    case ValueType::kInt64:
      return static_cast<double>(detail::readLe<int64_t>(p));
    case ValueType::kUint64:
      return static_cast<double>(detail::readLe<uint64_t>(p));
    case ValueType::kFloat32:
      return format.half ? float16ToDouble(detail::readLe<uint16_t>(p)) : static_cast<double>(detail::readLe<float>(p));
    case ValueType::kFloat64:
      return detail::readLe<double>(p);
    case ValueType::kString:
      break;
  }
  return 0.0;
}

}  // namespace pj_drone::ardupilot
