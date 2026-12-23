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
  size_t log_pos = 0;
  uint8_t length = 0;
};

// Chunks that each start where the previous one ended; the rules are in docs/ardupilot/file_decode_steps.md.
struct FileVersion {
  uint64_t start_offset = 0;  // offset of the first chunk; the bytes before it were never logged
  uint64_t size = 0;          // bytes the log holds
  std::vector<FileChunk> chunks;
  std::string sha256;  // of the content

  bool hasHead() const {
    return start_offset == 0;
  }
  // The offset that continues this version; 64-bit so it cannot wrap.
  uint64_t endOffset() const {
    return start_offset + size;
  }
};

struct EmbeddedFile {
  // Valid UTF-8: invalid bytes, control characters and a '%' that reads like an escape become %XX, so distinct names in
  // the log never collide.
  std::string name;
  std::vector<FileVersion> versions;  // in log order, without repeated content; empty if no record was usable
};

// SHA-256 of the content as read from `log` now; empty if a chunk lies outside it.
std::string fileVersionDigest(const FileVersion& version, const uint8_t* log, size_t log_length);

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
  std::unordered_map<std::string, std::vector<FileVersion>> versions_by_name_;
  std::vector<EmbeddedFile> files_;
};

}  // namespace pj_drone::ardupilot
