// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>

#include "pj_drone_core/ardupilot_new/common/le.hpp"

namespace pj_drone::ardupilot_new {

/// An IEEE 754 half-precision value (format character 'g') as a double.
double float16ToDouble(uint16_t bits);

/// The value of a number field as a double, as the log stores it (no unit multiplier applied). 0 for a format that is
/// not a number. Inline: the decode loop calls it for every scaled value of the log.
inline double decodeDouble(const uint8_t* p, char fmt) {
  switch (fmt) {
    case 'Q':
      return static_cast<double>(detail::readLe<uint64_t>(p));
    case 'q':
      return static_cast<double>(detail::readLe<int64_t>(p));
    case 'd':
      return detail::readLe<double>(p);
    case 'f':
      return static_cast<double>(detail::readLe<float>(p));
    case 'g':
      return float16ToDouble(detail::readLe<uint16_t>(p));
    case 'I':
    case 'E':
      return static_cast<double>(detail::readLe<uint32_t>(p));
    case 'i':
    case 'L':
    case 'e':
      return static_cast<double>(detail::readLe<int32_t>(p));
    case 'H':
    case 'C':
      return static_cast<double>(detail::readLe<uint16_t>(p));
    case 'h':
    case 'c':
      return static_cast<double>(detail::readLe<int16_t>(p));
    case 'B':
    case 'M':
      return static_cast<double>(detail::readLe<uint8_t>(p));
    case 'b':
      return static_cast<double>(detail::readLe<int8_t>(p));
    default:
      return 0.0;
  }
}

}  // namespace pj_drone::ardupilot_new
