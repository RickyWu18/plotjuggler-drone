// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot/collectors/file_collector.hpp"

#include <algorithm>
#include <cctype>
#include <cstddef>
#include <set>
#include <utility>

#include "pj_drone_core/ardupilot/walk/walk.hpp"
#include "pj_drone_core/util/sha256.hpp"

namespace pj_drone::ardupilot {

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

std::string sanitizeFileName(std::string_view raw) {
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

// Keeps only the latest of the versions with the same content. One without its head never replaces one that has it.
void removeRepeatedContent(std::vector<FileVersion>& versions) {
  std::set<std::pair<FileStatus, std::string>> seen;
  const auto removed = std::remove_if(versions.rbegin(), versions.rend(), [&seen](const FileVersion& version) {
    return !seen.emplace(version.status, version.sha256).second;
  });
  versions.erase(versions.begin(), removed.base());
}

}  // namespace

uint64_t FileVersion::dataSize() const {
  uint64_t size = 0;
  for (const FileChunk& c : chunks) {
    size += c.length;
  }
  return size;
}

std::string fileVersionDigest(const FileVersion& version, const uint8_t* log, size_t log_length) {
  util::Sha256 hasher;
  for (const FileChunk& c : version.chunks) {
    if (c.log_pos > log_length || c.length > log_length - c.log_pos) {
      return {};
    }
    hasher.update(log + c.log_pos, c.length);
  }
  return hasher.hexDigest();
}

Action FileCollector::onRow(const RowView& row) {
  const std::string_view name = name_.read(row);
  if (name.empty()) {
    return Action::kContinue;
  }
  // Created before the length check, so a file with only unusable records is still listed.
  std::vector<FileVersion>& versions = versions_by_name_[std::string(name)];
  const uint8_t length = length_.read(row);
  const FieldLayout& data = data_.field(row);
  if (length == 0 || length > data.size) {
    return Action::kContinue;
  }

  const uint32_t offset = offset_.read(row);
  if (versions.empty() || offset != versions.back().next_offset) {
    FileVersion& started = versions.emplace_back();
    started.status = offset == 0 ? FileStatus::kOk : FileStatus::kError;
    started.next_offset = offset;
  }
  FileVersion& current = versions.back();
  current.chunks.push_back({row.logPosition() + data.offset, length});
  current.next_offset += length;
  return Action::kContinue;
}

void FileCollector::finish(const WalkResult& result) {
  for (auto& [name, versions] : versions_by_name_) {
    for (FileVersion& version : versions) {
      version.sha256 = fileVersionDigest(version, result.log.data, result.log.size);
    }
    removeRepeatedContent(versions);
    files_.push_back({sanitizeFileName(name), std::move(versions)});
  }
  versions_by_name_.clear();
  std::sort(files_.begin(), files_.end(), [](const EmbeddedFile& a, const EmbeddedFile& b) { return a.name < b.name; });
}

std::vector<EmbeddedFile> FileCollector::take() {
  return std::exchange(files_, {});
}

}  // namespace pj_drone::ardupilot
