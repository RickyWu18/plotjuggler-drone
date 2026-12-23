// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>
#include <string>
#include <vector>

// Writes synthetic ArduPilot BIN packets for the ardupilot tests.
namespace bin_builder_new {

using Bytes = std::vector<uint8_t>;

constexpr uint8_t kUnitType = 200;
constexpr uint8_t kMultType = 201;
constexpr uint8_t kFmtuType = 202;
constexpr uint8_t kFileType = 203;

template <typename T>
void put(Bytes& out, T v) {
  const auto* p = reinterpret_cast<const uint8_t*>(&v);
  out.insert(out.end(), p, p + sizeof(T));
}

inline void putStr(Bytes& out, const std::string& s, size_t width) {
  for (size_t i = 0; i < width; i++) {
    out.push_back(i < s.size() ? static_cast<uint8_t>(s[i]) : uint8_t{0});
  }
}

inline void header(Bytes& out, uint8_t msgid) {
  out.push_back(0xA3);
  out.push_back(0x95);
  out.push_back(msgid);
}

inline void fmt(
    Bytes& out, uint8_t type, uint8_t len, const std::string& name, const std::string& format,
    const std::string& labels) {
  header(out, 128);
  out.push_back(type);
  out.push_back(len);
  putStr(out, name, 4);
  putStr(out, format, 16);
  putStr(out, labels, 64);
}

/// FMT rows of the UNIT, MULT and FMTU messages, as ArduPilot writes them.
inline void metaFormats(Bytes& out) {
  fmt(out, kUnitType, 3 + 8 + 1 + 64, "UNIT", "QbZ", "TimeUS,Id,Label");
  fmt(out, kMultType, 3 + 8 + 1 + 8, "MULT", "Qbd", "TimeUS,Id,Mult");
  fmt(out, kFmtuType, 3 + 8 + 1 + 16 + 16, "FMTU", "QBNN", "TimeUS,FmtType,UnitIds,MultIds");
}

inline void unit(Bytes& out, char id, const std::string& label) {
  header(out, kUnitType);
  put<uint64_t>(out, 0);
  put<int8_t>(out, static_cast<int8_t>(id));
  putStr(out, label, 64);
}

inline void mult(Bytes& out, char id, double value) {
  header(out, kMultType);
  put<uint64_t>(out, 0);
  put<int8_t>(out, static_cast<int8_t>(id));
  put<double>(out, value);
}

inline void fmtu(Bytes& out, uint8_t fmt_type, const std::string& unit_ids, const std::string& mult_ids) {
  header(out, kFmtuType);
  put<uint64_t>(out, 0);
  put<uint8_t>(out, fmt_type);
  putStr(out, unit_ids, 16);
  putStr(out, mult_ids, 16);
}

/// FMT row of the FILE message, as ArduPilot writes it.
inline void fileFormat(Bytes& out) {
  fmt(out, kFileType, 3 + 8 + 16 + 4 + 1 + 64, "FILE", "QNIBZ", "TimeUS,FileName,Offset,Length,Data");
}

/// One chunk of an embedded file. `declared` is the Length field, for records where it does not match `data`.
inline void fileChunk(Bytes& out, const std::string& name, uint32_t offset, const std::string& data, uint8_t declared) {
  header(out, kFileType);
  put<uint64_t>(out, 1);
  putStr(out, name, 16);
  put<uint32_t>(out, offset);
  put<uint8_t>(out, declared);
  putStr(out, data, 64);
}

inline void fileChunk(Bytes& out, const std::string& name, uint32_t offset, const std::string& data) {
  fileChunk(out, name, offset, data, static_cast<uint8_t>(data.size()));
}

}  // namespace bin_builder_new
