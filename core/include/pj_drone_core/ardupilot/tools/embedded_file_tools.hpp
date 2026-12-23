// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#include "pj_drone_core/ardupilot/collectors/file_collector.hpp"

namespace pj_drone::ardupilot {

// A suggestion for callers that let nobody choose: the largest kOk version, the latest if several are equally large.
// Without a kOk version, the one with the most data; nullptr if there is none at all.
const FileVersion* defaultVersion(const EmbeddedFile& file);

// False for a name that could escape the export folder or is invalid on common file systems.
bool isSafeExportName(std::string_view name);

// True if `name` is safe and `version` has its head; false if `version` is null.
bool canExport(std::string_view name, const FileVersion* version);

// The names that already exist in `dir`.
std::vector<std::string> findExportConflicts(const std::vector<std::string>& names, const std::filesystem::path& dir);

struct ExportItem {
  std::string name;
  const FileVersion* version;  // never null; must outlive the export
};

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
