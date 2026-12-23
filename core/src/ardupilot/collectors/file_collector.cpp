// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot/collectors/file_collector.hpp"

#include <algorithm>
#include <cstddef>
#include <set>
#include <utility>

#include "pj_drone_core/ardupilot/walk/walk.hpp"
#include "pj_drone_core/util/sha256.hpp"
#include "pj_drone_core/util/utf8.hpp"

namespace pj_drone::ardupilot {

namespace {

// Keeps only the latest of the versions with the same content. One without its head never replaces one that has it.
void removeRepeatedContent(std::vector<FileVersion>& versions) {
  std::set<std::pair<bool, std::string>> seen;
  const auto removed = std::remove_if(versions.rbegin(), versions.rend(), [&seen](const FileVersion& version) {
    return !seen.emplace(version.hasHead(), version.sha256).second;
  });
  versions.erase(versions.begin(), removed.base());
}

}  // namespace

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
  if (versions.empty() || offset != versions.back().endOffset()) {
    versions.emplace_back().start_offset = offset;
  }
  FileVersion& current = versions.back();
  current.chunks.push_back({row.logPosition() + data.offset, length});
  current.size += length;
  return Action::kContinue;
}

void FileCollector::finish(const WalkResult& result) {
  for (auto& [name, versions] : versions_by_name_) {
    for (FileVersion& version : versions) {
      version.sha256 = fileVersionDigest(version, result.log.data, result.log.size);
    }
    removeRepeatedContent(versions);
    files_.push_back({util::escapeToUtf8(name), std::move(versions)});
  }
  versions_by_name_.clear();
  std::sort(files_.begin(), files_.end(), [](const EmbeddedFile& a, const EmbeddedFile& b) { return a.name < b.name; });
}

std::vector<EmbeddedFile> FileCollector::take() {
  return std::exchange(files_, {});
}

}  // namespace pj_drone::ardupilot
