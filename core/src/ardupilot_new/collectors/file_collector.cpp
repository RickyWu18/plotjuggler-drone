// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/collectors/file_collector.hpp"

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <map>
#include <utility>

#include "pj_drone_core/ardupilot_new/walk/walk.hpp"
#include "pj_drone_core/util/sha256.hpp"

namespace pj_drone::ardupilot_new {

namespace {

constexpr size_t kMaxEmbeddedFileSize = size_t{256} * 1024 * 1024;  // a file longer than this is not indexed

// Printable-ASCII form of a name taken from the log (see EmbeddedFile::name). The mapping is injective.
std::string sanitizeFileName(std::string_view raw) {
  static constexpr char kHex[] = "0123456789ABCDEF";
  std::string out;
  out.reserve(raw.size());
  for (const char ch : raw) {
    const auto u = static_cast<unsigned char>(ch);
    if (u >= 0x20 && u <= 0x7E && u != '%') {
      out += ch;
    } else {
      out += '%';
      out += kHex[u >> 4];
      out += kHex[u & 0x0F];
    }
  }
  return out;
}

}  // namespace

std::vector<FileSegment> layoutEmbeddedFile(EmbeddedFile& file) {
  // Offsets and sizes are 64-bit so offset + length cannot wrap on 32-bit targets.
  struct Run {
    uint64_t end;
    size_t log_pos;  // log position of the byte at the run's start
  };
  // Disjoint runs keyed by start offset. Chunks are applied in log order, so a later chunk replaces what an
  // earlier one provided for the same bytes.
  std::map<uint64_t, Run> runs;
  file.overlap_bytes = 0;
  file.estimated_size = 0;

  for (const FileChunk& c : file.chunks) {
    const uint64_t start = c.offset;
    const uint64_t end = start + c.length;
    file.estimated_size = std::max<uint64_t>(file.estimated_size, start + c.declared_length);

    auto it = runs.lower_bound(start);
    if (it != runs.begin()) {
      auto prev = std::prev(it);
      if (prev->second.end > start) {
        it = prev;
      }
    }
    while (it != runs.end() && it->first < end) {
      const uint64_t run_start = it->first;
      const Run run = it->second;
      it = runs.erase(it);
      file.overlap_bytes += std::min(run.end, end) - std::max(run_start, start);
      if (run_start < start) {
        runs.emplace(run_start, Run{start, run.log_pos});
      }
      if (run.end > end) {
        it = runs.emplace(end, Run{run.end, run.log_pos + static_cast<size_t>(end - run_start)}).first;
        ++it;
      }
    }
    runs[start] = Run{end, c.log_pos};
  }

  std::vector<FileSegment> segments;
  uint64_t cursor = 0;
  file.covered_bytes = 0;
  file.gap_bytes = 0;
  for (const auto& [start, run] : runs) {
    if (start > cursor) {
      segments.push_back({cursor, start - cursor, 0, true});
      file.gap_bytes += start - cursor;
    }
    segments.push_back({start, run.end - start, run.log_pos, false});
    file.covered_bytes += run.end - start;
    cursor = run.end;
  }
  file.size = cursor;
  return segments;
}

std::string embeddedFileDigest(const EmbeddedFile& file, const uint8_t* log, size_t log_length) {
  util::Sha256 hasher;
  const auto put_u64 = [&hasher](uint64_t v) {
    uint8_t bytes[8];
    for (size_t i = 0; i < 8; i++) {
      bytes[i] = static_cast<uint8_t>(v >> (8 * i));
    }
    hasher.update(bytes, sizeof(bytes));
  };

  put_u64(file.raw_name.size());
  hasher.update(reinterpret_cast<const uint8_t*>(file.raw_name.data()), file.raw_name.size());
  put_u64(file.chunks.size());
  for (const FileChunk& c : file.chunks) {
    if (c.log_pos > log_length || c.length > log_length - c.log_pos) {
      return {};
    }
    const uint8_t fixed[6] = {
        static_cast<uint8_t>(c.offset),
        static_cast<uint8_t>(c.offset >> 8),
        static_cast<uint8_t>(c.offset >> 16),
        static_cast<uint8_t>(c.offset >> 24),
        c.declared_length,
        c.length};
    hasher.update(fixed, sizeof(fixed));
    hasher.update(log + c.log_pos, c.length);
  }
  return hasher.hexDigest();
}

Action FileCollector::onRow(const RowView& row) {
  const std::string_view name = name_.read(row);
  const uint8_t declared = length_.read(row);
  const FieldLayout& data = data_.field(row);
  const size_t stored = std::min<size_t>(declared, data.size);
  if (name.empty() || stored == 0) {
    return Action::kContinue;
  }
  FileChunk chunk;
  chunk.offset = offset_.read(row);
  chunk.declared_length = declared;
  chunk.length = static_cast<uint8_t>(stored);
  chunk.log_pos = row.logPosition() + data.offset;
  chunks_[std::string(name)].push_back(chunk);
  return Action::kContinue;
}

void FileCollector::finish(const WalkResult& result) {
  for (auto& [name, chunks] : chunks_) {
    EmbeddedFile file;
    file.raw_name = name;
    file.name = sanitizeFileName(name);
    file.chunks = std::move(chunks);
    layoutEmbeddedFile(file);
    if (file.size > kMaxEmbeddedFileSize) {
      continue;
    }
    file.sha256 = embeddedFileDigest(file, result.log.data, result.log.size);
    if (!file.sha256.empty()) {
      files_.push_back(std::move(file));
    }
  }
  chunks_.clear();
  std::sort(files_.begin(), files_.end(), [](const EmbeddedFile& a, const EmbeddedFile& b) { return a.name < b.name; });
}

std::vector<EmbeddedFile> FileCollector::take() {
  return std::exchange(files_, {});
}

}  // namespace pj_drone::ardupilot_new
