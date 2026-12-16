// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/common/value_codec.hpp"

#include <cstring>

namespace pj_drone::ardupilot_new {

double float16ToDouble(uint16_t bits) {
  const uint32_t sign = (bits >> 15) & 0x1U;
  const uint32_t exponent = (bits >> 10) & 0x1FU;
  const uint32_t mantissa = bits & 0x3FFU;

  uint32_t f;
  if (exponent == 0) {
    if (mantissa == 0) {
      f = sign << 31;
    } else {
      int32_t e = 1;
      uint32_t m = mantissa;
      while (!(m & 0x400U)) {
        m <<= 1;
        e--;
      }
      m &= ~0x400U;
      f = (sign << 31) | (static_cast<uint32_t>(e + 127 - 15) << 23) | (m << 13);
    }
  } else if (exponent == 31) {
    f = (sign << 31) | (0xFFU << 23) | (mantissa << 13);
  } else {
    f = (sign << 31) | ((exponent + 127 - 15) << 23) | (mantissa << 13);
  }

  float result;
  std::memcpy(&result, &f, 4);
  return static_cast<double>(result);
}

}  // namespace pj_drone::ardupilot_new
