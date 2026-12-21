// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "pj_drone_core/ardupilot/collectors/file_collector.hpp"

namespace pj_drone::ardupilot {

// Fails on a gap rather than filling it with invented bytes.
bool streamEmbeddedFile(
    const EmbeddedFile& file, const uint8_t* log, size_t log_length,
    const std::function<bool(const uint8_t*, size_t)>& write);

std::vector<std::string> embeddedFileWarnings(const EmbeddedFile& file);

enum class FileStatus { kOk, kWarning, kCannotExport };

struct FileCheck {
  FileStatus status = FileStatus::kOk;
  std::vector<std::string> details;  // blocking findings first
};

FileCheck checkEmbeddedFile(const EmbeddedFile& file);

// `name` comes from the log and is untrusted: nullopt for anything that could escape `dir` (absolute or
// drive-relative paths, "..", symlinks) or is invalid on common file systems.
std::optional<std::filesystem::path> resolveExportPath(const std::filesystem::path& dir, std::string_view name);

std::vector<std::string> findExportConflicts(
    const std::vector<const EmbeddedFile*>& files, const std::filesystem::path& dir);

enum class OverwritePolicy { kOverwrite, kSkipExisting };

struct ExportFailure {
  std::string name;
  std::string reason;
};

struct ExportResult {
  size_t exported = 0;
  std::vector<std::string> skipped;
  std::vector<ExportFailure> failed;
  std::vector<std::string> warnings;
};

// The log is not parsed again, so the file may have changed since the scan: the chunks must reproduce the scanned
// SHA-256 both before writing and again before the ".part" file is moved into place. Files whose targets collide all
// fail instead of overwriting each other.
ExportResult exportEmbeddedFiles(
    const std::filesystem::path& log_path, const std::vector<const EmbeddedFile*>& files,
    const std::filesystem::path& dir, OverwritePolicy policy);

}  // namespace pj_drone::ardupilot
