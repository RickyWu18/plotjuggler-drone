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

enum class FileStatus { kOk, kError };

// Only the position is recorded, so the walk never holds file contents in memory.
struct FileChunk {
  size_t log_pos = 0;
  uint8_t length = 0;
};

// Chunks that each start where the previous one ended; the rules are in docs/ardupilot/file_decode_steps.md.
struct FileVersion {
  FileStatus status = FileStatus::kError;  // kOk if the first chunk has offset 0
  uint64_t next_offset = 0;                // the offset that continues this version; 64-bit so it cannot wrap
  std::vector<FileChunk> chunks;
  std::string sha256;  // of the content

  uint64_t dataSize() const;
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
