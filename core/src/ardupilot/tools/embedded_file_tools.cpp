// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot/tools/embedded_file_tools.hpp"

#include <algorithm>
#include <cstdio>
#include <map>
#include <optional>
#include <utility>

#include "pj_drone_core/io/exclusive_file.hpp"
#include "pj_drone_core/io/mapped_file.hpp"
#include "pj_drone_core/io/utf8_path.hpp"

namespace pj_drone::ardupilot {

namespace {

// ASCII only: names are UTF-8, which a locale-dependent tolower() would corrupt.
std::string toLower(std::string_view s) {
  std::string out(s);
  std::transform(out.begin(), out.end(), out.begin(), [](char c) {
    return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
  });
  return out;
}

constexpr size_t kMaxNameLength = 1024;
constexpr size_t kMaxComponentLength = 255;

bool isReservedDeviceName(const std::string& component) {
  // Windows treats "CON", "con.txt", ... as devices whatever the extension.
  std::string stem = toLower(component.substr(0, component.find('.')));
  while (!stem.empty() && stem.back() == ' ') {
    stem.pop_back();
  }
  if (stem == "con" || stem == "prn" || stem == "aux" || stem == "nul") {
    return true;
  }
  return stem.size() == 4 && (stem.compare(0, 3, "com") == 0 || stem.compare(0, 3, "lpt") == 0) && stem[3] >= '0' &&
         stem[3] <= '9';
}

bool isSafeComponent(const std::string& c) {
  if (c.empty() || c == "." || c == ".." || c.size() > kMaxComponentLength) {
    return false;
  }
  // A trailing dot or space is silently dropped by Windows, so "x." would alias "x".
  if (c.back() == '.' || c.back() == ' ') {
    return false;
  }
  for (const char ch : c) {
    const auto u = static_cast<unsigned char>(ch);
    if (u < 0x20 || u == 0x7F || std::string_view("<>:\"|?*").find(ch) != std::string_view::npos) {
      return false;
    }
  }
  return !isReservedDeviceName(c);
}

std::optional<std::filesystem::path> safeRelativePath(std::string_view name) {
  if (name.empty() || name.size() > kMaxNameLength || name.front() == '/' || name.front() == '\\') {
    return std::nullopt;
  }

  // Both separators split components on every platform, so a name cannot mean different things per OS.
  std::filesystem::path relative;
  size_t start = 0;
  while (start <= name.size()) {
    size_t end = name.find_first_of("/\\", start);
    if (end == std::string_view::npos) {
      end = name.size();
    }
    const std::string component(name.substr(start, end - start));
    if (!isSafeComponent(component)) {
      return std::nullopt;
    }
    relative /= io::pathFromUtf8(component);
    start = end + 1;
  }
  return relative;
}

// `name` comes from the log and is untrusted: nullopt if it is not safe or a symlink leads out of `dir`.
std::optional<std::filesystem::path> resolveExportPath(const std::filesystem::path& dir, std::string_view name) {
  const auto relative = safeRelativePath(name);
  if (!relative) {
    return std::nullopt;
  }

  std::error_code ec;
  const auto canonical_dir = std::filesystem::weakly_canonical(dir, ec);
  if (ec) {
    return std::nullopt;
  }
  const auto target = dir / *relative;
  const auto canonical_target = std::filesystem::weakly_canonical(target, ec);
  if (ec) {
    return std::nullopt;
  }
  // Symbolic links / junctions are resolved by weakly_canonical, so a link pointing out of `dir` shows up here.
  const auto rel_to_dir = canonical_target.lexically_relative(canonical_dir);
  if (rel_to_dir.empty() || rel_to_dir.is_absolute() || *rel_to_dir.begin() == "..") {
    return std::nullopt;
  }
  return target;
}

std::string collisionKey(const std::filesystem::path& path) {
  const auto utf8 = path.generic_u8string();  // generic_string() throws on characters outside the Windows code page
  std::string key(utf8.begin(), utf8.end());
#ifdef _WIN32
  key = toLower(key);
#endif
  return key;
}

}  // namespace

const FileVersion* defaultVersion(const EmbeddedFile& file) {
  const FileVersion* best = nullptr;
  uint64_t best_size = 0;
  for (const FileVersion& version : file.versions) {
    const uint64_t size = version.dataSize();
    const bool same_status = best != nullptr && version.status == best->status;
    if (best == nullptr || (same_status ? size >= best_size : version.status == FileStatus::kOk)) {
      best = &version;
      best_size = size;
    }
  }
  return best;
}

bool isSafeExportName(std::string_view name) {
  return safeRelativePath(name).has_value();
}

bool canExport(std::string_view name, const FileVersion* version) {
  return version != nullptr && version->status == FileStatus::kOk && isSafeExportName(name);
}

std::vector<std::string> findExportConflicts(const std::vector<std::string>& names, const std::filesystem::path& dir) {
  std::vector<std::string> conflicts;
  for (const std::string& name : names) {
    const auto path = resolveExportPath(dir, name);
    std::error_code ec;
    if (path && std::filesystem::exists(std::filesystem::symlink_status(*path, ec))) {
      conflicts.push_back(name);
    }
  }
  return conflicts;
}

ExportResult exportEmbeddedFiles(
    const std::filesystem::path& log_path, const std::vector<ExportItem>& items, const std::filesystem::path& dir,
    OverwritePolicy policy) {
  ExportResult result;
  const auto fail = [&result](const ExportItem& item, std::string reason) {
    result.failed.push_back({item.name, std::move(reason)});
  };

  // "a/b" and "a\b" resolve to the same target; writing neither beats silently keeping one.
  std::map<std::string, size_t> target_uses;
  for (const ExportItem& item : items) {
    if (const auto target = resolveExportPath(dir, item.name)) {
      target_uses[collisionKey(*target)]++;
    }
  }

  std::vector<std::filesystem::path> written;
  io::MappedFile log;
  std::string open_error;
  const bool opened = log.open(log_path, &open_error);

  for (const ExportItem& item : items) {
    if (!opened) {
      fail(item, "cannot read log: " + open_error);
      continue;
    }
    if (item.version->status == FileStatus::kError) {
      fail(item, "the start of the file is missing");
      continue;
    }

    // An empty digest (chunk outside a shortened log) must not match an unset stored digest.
    const auto matches_scan = [&] {
      const std::string digest = fileVersionDigest(*item.version, log.data(), log.size());
      return !digest.empty() && digest == item.version->sha256;
    };
    if (!matches_scan()) {
      fail(item, "log changed since it was scanned");
      continue;
    }

    const auto path = resolveExportPath(dir, item.name);
    if (!path) {
      fail(item, "unsafe file name");
      continue;
    }
    if (target_uses[collisionKey(*path)] > 1) {
      fail(item, "another file in this export has the same target path");
      continue;
    }
    std::error_code ec;
    const auto existing = std::filesystem::symlink_status(*path, ec);
    const bool exists = std::filesystem::exists(existing);
    if (exists && !std::filesystem::is_regular_file(existing)) {
      fail(item, "target exists and is not a regular file");
      continue;
    }
    // The file system may fold names that collisionKey() keeps apart, such as non-ASCII letter case.
    const auto is_target = [&path, &ec](const std::filesystem::path& other) {
      return std::filesystem::equivalent(*path, other, ec);
    };
    if (exists && std::any_of(written.begin(), written.end(), is_target)) {
      fail(item, "another file in this export has the same target path");
      continue;
    }
    if (exists && policy == OverwritePolicy::kSkipExisting) {
      result.skipped.push_back(item.name);
      continue;
    }

    std::filesystem::create_directories(path->parent_path(), ec);
    if (ec) {
      fail(item, "cannot create directory");
      continue;
    }

    // Exclusive creation: never write into an existing file or through a link planted at the temporary name.
    auto part = *path;
    part += ".part";
    std::FILE* out = io::createExclusive(part);
    for (int n = 1; out == nullptr && n < 1000 && std::filesystem::exists(std::filesystem::symlink_status(part, ec));
         n++) {
      part = *path;
      part += "." + std::to_string(n) + ".part";
      out = io::createExclusive(part);
    }
    if (out == nullptr) {
      fail(item, "could not create temporary file");
      continue;
    }
    // matches_scan() has checked that every chunk lies inside the log.
    const std::vector<FileChunk>& chunks = item.version->chunks;
    bool wrote = std::all_of(chunks.begin(), chunks.end(), [&log, out](const FileChunk& c) {
      return std::fwrite(log.data() + c.log_pos, 1, c.length, out) == c.length;
    });
    wrote = std::fclose(out) == 0 && wrote;
    if (!wrote) {
      std::filesystem::remove(part, ec);
      fail(item, "could not write file");
      continue;
    }
    // The log may have been modified under the mapping while we wrote.
    if (!matches_scan()) {
      std::filesystem::remove(part, ec);
      fail(item, "log changed while exporting");
      continue;
    }
    // A file may have appeared since the check above.
    if (policy == OverwritePolicy::kSkipExisting &&
        std::filesystem::exists(std::filesystem::symlink_status(*path, ec))) {
      std::filesystem::remove(part, ec);
      result.skipped.push_back(item.name);
      continue;
    }
    std::filesystem::rename(part, *path, ec);
    if (ec) {
      std::filesystem::remove(part, ec);
      fail(item, "could not move file into place");
      continue;
    }

    written.push_back(*path);
    result.exported++;
  }
  return result;
}

}  // namespace pj_drone::ardupilot
