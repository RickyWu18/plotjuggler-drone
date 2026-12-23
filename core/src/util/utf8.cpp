// SPDX-License-Identifier: MIT

#include "pj_drone_core/util/utf8.hpp"

#include <cctype>
#include <cstddef>

namespace pj_drone::util {

namespace {

// Length of the well-formed UTF-8 sequence (RFC 3629) starting at s[i], 0 if there is none.
size_t utf8SequenceLength(std::string_view s, size_t i) {
  const auto at = [&s](size_t k) { return static_cast<unsigned char>(s[k]); };
  const unsigned char lead = at(i);
  if (lead < 0x80) {
    return 1;
  }
  size_t length = 0;
  unsigned char low = 0x80;  // allowed range of the second byte
  unsigned char high = 0xBF;
  if (lead >= 0xC2 && lead <= 0xDF) {
    length = 2;
  } else if (lead >= 0xE0 && lead <= 0xEF) {
    length = 3;
    low = lead == 0xE0 ? 0xA0 : low;    // overlong
    high = lead == 0xED ? 0x9F : high;  // surrogate
  } else if (lead >= 0xF0 && lead <= 0xF4) {
    length = 4;
    low = lead == 0xF0 ? 0x90 : low;    // overlong
    high = lead == 0xF4 ? 0x8F : high;  // above U+10FFFF
  } else {
    return 0;
  }
  if (i + length > s.size() || at(i + 1) < low || at(i + 1) > high) {
    return 0;
  }
  for (size_t k = 2; k < length; k++) {
    if (at(i + k) < 0x80 || at(i + k) > 0xBF) {
      return 0;
    }
  }
  return length;
}

}  // namespace

std::string escapeToUtf8(std::string_view raw) {
  static constexpr char kHex[] = "0123456789ABCDEF";
  const auto is_hex = [](char c) { return std::isxdigit(static_cast<unsigned char>(c)) != 0; };
  std::string out;
  out.reserve(raw.size());
  for (size_t i = 0; i < raw.size();) {
    const auto u = static_cast<unsigned char>(raw[i]);
    const size_t length = utf8SequenceLength(raw, i);
    const bool control = (length == 1 && (u < 0x20 || u == 0x7F)) ||
                         (length == 2 && u == 0xC2 && static_cast<unsigned char>(raw[i + 1]) < 0xA0);
    const bool reads_like_escape = u == '%' && i + 2 < raw.size() && is_hex(raw[i + 1]) && is_hex(raw[i + 2]);
    if (length == 0 || control || reads_like_escape) {
      out += '%';
      out += kHex[u >> 4];
      out += kHex[u & 0x0F];
      i++;
    } else {
      out += raw.substr(i, length);
      i += length;
    }
  }
  return out;
}

}  // namespace pj_drone::util
