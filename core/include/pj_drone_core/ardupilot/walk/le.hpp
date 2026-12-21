// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <string_view>

namespace pj_drone::ardupilot::detail {

// memcpy because the log is unaligned; no byte swap because every supported host is little-endian like the log.
template <typename T>
T readLe(const uint8_t* p) {
  T value;
  std::memcpy(&value, p, sizeof(T));
  return value;
}

// Zero-padded, not necessarily terminated.
inline std::string_view readText(const uint8_t* p, size_t max_len) {
  const char* s = reinterpret_cast<const char*>(p);
  size_t len = 0;
  while (len < max_len && s[len] != '\0') {
    len++;
  }
  return std::string_view(s, len);
}

}  // namespace pj_drone::ardupilot::detail
