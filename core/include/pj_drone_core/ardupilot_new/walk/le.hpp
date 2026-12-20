// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>

namespace pj_drone::ardupilot_new::detail {

/// Reads a little-endian value. The log is little-endian and unaligned; the supported hosts are little-endian too.
template <typename T>
T readLe(const uint8_t* p) {
  T value;
  std::memcpy(&value, p, sizeof(T));
  return value;
}

/// A zero-padded (not necessarily terminated) text field.
inline std::string_view readText(const uint8_t* p, size_t max_len) {
  const char* s = reinterpret_cast<const char*>(p);
  size_t len = 0;
  while (len < max_len && s[len] != '\0') {
    len++;
  }
  return std::string_view(s, len);
}

}  // namespace pj_drone::ardupilot_new::detail
