// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>
#include <string>
#include <vector>

// Writes synthetic ArduPilot BIN packets for the parser tests.
namespace bin_builder {

template <typename T>
void put(std::vector<uint8_t>& out, T v) {
  const auto* p = reinterpret_cast<const uint8_t*>(&v);
  out.insert(out.end(), p, p + sizeof(T));
}

inline void putStr(std::vector<uint8_t>& out, const std::string& s, size_t width) {
  for (size_t i = 0; i < width; i++) {
    out.push_back(i < s.size() ? static_cast<uint8_t>(s[i]) : uint8_t{0});
  }
}

inline void header(std::vector<uint8_t>& out, uint8_t msgid) {
  out.push_back(0xA3);
  out.push_back(0x95);
  out.push_back(msgid);
}

inline void fmt(
    std::vector<uint8_t>& out, uint8_t type, uint8_t len, const std::string& name, const std::string& format,
    const std::string& labels) {
  header(out, 128);
  out.push_back(type);
  out.push_back(len);
  putStr(out, name, 4);
  putStr(out, format, 16);
  putStr(out, labels, 64);
}

}  // namespace bin_builder
