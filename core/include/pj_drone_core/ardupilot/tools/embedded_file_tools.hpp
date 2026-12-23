// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <filesystem>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "pj_drone_core/ardupilot/collectors/file_collector.hpp"

namespace pj_drone::ardupilot {

// Index of the version to use when nobody chooses: the largest one with its head, the latest if several are equally
// large. If none has its head, the one with the most data; nullopt if there is no version.
std::optional<size_t> defaultVersion(const EmbeddedFile& file);

// False for a name that could escape the export folder or is invalid on common file systems.
bool isSafeExportName(std::string_view name);

// True if `name` is safe and `version` has its head; false if `version` is null.
bool canExport(std::string_view name, const FileVersion* version);

struct ExportItem {
  std::string name;
  const FileVersion* version;  // never null in an export, and must outlive it
};

// The names of the items that already exist in `dir`; the versions are not looked at.
std::vector<std::string> findExportConflicts(const std::vector<ExportItem>& items, const std::filesystem::path& dir);

enum class OverwritePolicy { kOverwrite, kSkipExisting };

struct ExportFailure {
  std::string name;
  std::string reason;
};

struct ExportResult {
  size_t exported = 0;
  std::vector<std::string> skipped;
  std::vector<ExportFailure> failed;
};

// Writes exactly the given versions; which ones to export is the caller's decision, but one without its head fails. The
// log is not parsed again, so the file may have changed since the scan: the chunks must reproduce the scanned SHA-256
// both before writing and again before the ".part" file is moved into place. Items whose targets collide all fail
// instead of overwriting each other.
ExportResult exportEmbeddedFiles(
    const std::filesystem::path& log_path, const std::vector<ExportItem>& items, const std::filesystem::path& dir,
    OverwritePolicy policy);

}  // namespace pj_drone::ardupilot
