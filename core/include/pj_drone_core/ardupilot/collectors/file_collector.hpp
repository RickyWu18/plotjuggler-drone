// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "pj_drone_core/ardupilot/walk/collector.hpp"
#include "pj_drone_core/ardupilot/walk/field_binding.hpp"

namespace pj_drone::ardupilot {

// Only the position is recorded, so the walk never holds file contents in memory.
struct FileChunk {
  uint32_t offset = 0;
  uint8_t declared_length = 0;
  uint8_t length = 0;  // what is actually stored: min(Length, 64, Data size)
  size_t log_pos = 0;
};

struct EmbeddedFile {
  // raw_name percent-escaped to printable ASCII ('%' too), so distinct raw names never collide.
  std::string name;
  std::string raw_name;
  std::vector<FileChunk> chunks;
  uint64_t estimated_size = 0;  // from the declared lengths
  uint64_t size = 0;
  uint64_t covered_bytes = 0;
  uint64_t gap_bytes = 0;
  uint64_t overlap_bytes = 0;
  std::string sha256;
};

struct FileSegment {
  uint64_t file_offset = 0;
  uint64_t length = 0;
  size_t log_pos = 0;
  bool is_gap = false;
};

// Where chunks overlap, the later one in the log wins.
std::vector<FileSegment> layoutEmbeddedFile(EmbeddedFile& file);

// Hashes the FILE records, not the assembled content, so the cost follows the bytes the log holds rather than the size
// of any gap. Every field is fixed-size or length-prefixed so different records cannot hash alike.
std::string embeddedFileDigest(const EmbeddedFile& file, const uint8_t* log, size_t log_length);

class FileCollector final : public Collector {
 public:
  bool wants(const MessageLayout& layout) override {
    return bindAll(layout, name_, offset_, length_, data_);
  }
  Action onRow(const RowView& row) override;
  void finish(const WalkResult& result) override;

  std::vector<EmbeddedFile> take();

 private:
  FieldBinding<std::string_view> name_{"FILE.FileName"};
  FieldBinding<uint32_t> offset_{"FILE.Offset"};
  FieldBinding<uint8_t> length_{"FILE.Length"};
  FieldBinding<std::string_view> data_{"FILE.Data"};
  std::unordered_map<std::string, std::vector<FileChunk>> chunks_;
  std::vector<EmbeddedFile> files_;
};

}  // namespace pj_drone::ardupilot
