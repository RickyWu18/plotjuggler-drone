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
  if (c.empty() || c.size() > kMaxComponentLength) {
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
    std::string component(name.substr(start, end - start));
    // Windows drops trailing dots and spaces, so drop them everywhere. "." and ".." become empty and are rejected.
    component.erase(component.find_last_not_of(". ") + 1);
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

// True for a dangling symbolic link too.
bool existsNoFollow(const std::filesystem::path& path) {
  std::error_code ec;
  return std::filesystem::exists(std::filesystem::symlink_status(path, ec));
}

// A new file next to `target`, removed again unless moveTo() succeeds.
class PartFile {
 public:
  // Exclusive creation: never write into an existing file or through a link planted at the temporary name.
  explicit PartFile(const std::filesystem::path& target) {
    for (int n = 0; n < 1000; n++) {
      path_ = target;
      path_ += (n == 0 ? "" : "." + std::to_string(n)) + ".part";
      file_ = io::createExclusive(path_);
      if (file_ != nullptr || !existsNoFollow(path_)) {
        break;
      }
    }
    owned_ = file_ != nullptr;
  }
  ~PartFile() {
    close();
    if (owned_) {
      std::error_code ec;
      std::filesystem::remove(path_, ec);
    }
  }
  PartFile(const PartFile&) = delete;
  PartFile& operator=(const PartFile&) = delete;

  bool created() const {
    return owned_;
  }

  // Writes the whole content and closes the file. Every chunk must lie inside `log`.
  bool write(const FileVersion& version, const uint8_t* log) {
    const bool wrote = std::all_of(version.chunks.begin(), version.chunks.end(), [this, log](const FileChunk& c) {
      return std::fwrite(log + c.log_pos, 1, c.length, file_) == c.length;
    });
    return close() && wrote;
  }

  bool moveTo(const std::filesystem::path& target) {
    std::error_code ec;
    std::filesystem::rename(path_, target, ec);
    if (ec) {
      return false;
    }
    owned_ = false;
    return true;
  }

 private:
  bool close() {
    std::FILE* file = std::exchange(file_, nullptr);
    return file == nullptr || std::fclose(file) == 0;
  }

  std::filesystem::path path_;
  std::FILE* file_ = nullptr;
  bool owned_ = false;  // we created the file at path_ and have not moved it away
};

struct Outcome {
  enum class Kind { kExported, kSkipped, kFailed };
  Kind kind;
  std::string reason;  // only for kFailed
};

Outcome failed(std::string reason) {
  return {Outcome::Kind::kFailed, std::move(reason)};
}

// Writes one version to `target`, which must be a safe path that no other item of this export uses.
Outcome exportVersion(
    const FileVersion& version, const io::MappedFile& log, const std::filesystem::path& target,
    OverwritePolicy policy) {
  // An empty digest (chunk outside a shortened log) must not match an unset stored digest.
  const auto matches_scan = [&version, &log] {
    const std::string digest = fileVersionDigest(version, log.data(), log.size());
    return !digest.empty() && digest == version.sha256;
  };
  const auto must_skip = [&target, policy] {
    return policy == OverwritePolicy::kSkipExisting && existsNoFollow(target);
  };

  if (!matches_scan()) {
    return failed("log changed since it was scanned");
  }
  if (must_skip()) {
    return {Outcome::Kind::kSkipped, {}};
  }
  std::error_code ec;
  std::filesystem::create_directories(target.parent_path(), ec);
  if (ec) {
    return failed("cannot create directory");
  }
  PartFile part(target);
  if (!part.created()) {
    return failed("could not create temporary file");
  }
  if (!part.write(version, log.data())) {
    return failed("could not write file");
  }
  // The log may have been modified under the mapping while we wrote.
  if (!matches_scan()) {
    return failed("log changed while exporting");
  }
  // A file may have appeared since the check above.
  if (must_skip()) {
    return {Outcome::Kind::kSkipped, {}};
  }
  if (!part.moveTo(target)) {
    return failed("could not move file into place");
  }
  return {Outcome::Kind::kExported, {}};
}

}  // namespace

std::optional<size_t> defaultVersion(const EmbeddedFile& file) {
  // In reverse, because max_element() returns the first of equal elements and the latest must win.
  const auto best =
      std::max_element(file.versions.rbegin(), file.versions.rend(), [](const FileVersion& a, const FileVersion& b) {
        return std::pair(a.hasHead(), a.size) < std::pair(b.hasHead(), b.size);
      });
  if (best == file.versions.rend()) {
    return std::nullopt;
  }
  return static_cast<size_t>(file.versions.rend() - best) - 1;
}

bool isSafeExportName(std::string_view name) {
  return safeRelativePath(name).has_value();
}

bool canExport(std::string_view name, const FileVersion* version) {
  return version != nullptr && version->hasHead() && isSafeExportName(name);
}

std::vector<std::string> findExportConflicts(const std::vector<ExportItem>& items, const std::filesystem::path& dir) {
  std::vector<std::string> conflicts;
  for (const ExportItem& item : items) {
    const auto path = resolveExportPath(dir, item.name);
    if (path && existsNoFollow(*path)) {
      conflicts.push_back(item.name);
    }
  }
  return conflicts;
}

ExportResult exportEmbeddedFiles(
    const std::filesystem::path& log_path, const std::vector<ExportItem>& items, const std::filesystem::path& dir,
    OverwritePolicy policy) {
  // "a/b" and "a\b" resolve to the same target; writing neither beats silently keeping one.
  std::map<std::string, size_t> target_uses;
  for (const ExportItem& item : items) {
    if (const auto target = resolveExportPath(dir, item.name)) {
      target_uses[collisionKey(*target)]++;
    }
  }

  io::MappedFile log;
  std::string open_error;
  const bool opened = log.open(log_path, &open_error);
  std::vector<std::filesystem::path> written;

  const auto export_item = [&](const ExportItem& item) -> Outcome {
    if (!opened) {
      return failed("cannot read log: " + open_error);
    }
    if (!item.version->hasHead()) {
      return failed("the start of the file is missing");
    }
    const auto target = resolveExportPath(dir, item.name);
    if (!target) {
      return failed("unsafe file name");
    }
    std::error_code ec;
    const auto existing = std::filesystem::symlink_status(*target, ec);
    const bool exists = std::filesystem::exists(existing);
    // The file system may fold names that collisionKey() keeps apart, such as non-ASCII letter case.
    const auto is_target = [&target, &ec](const std::filesystem::path& other) {
      return std::filesystem::equivalent(*target, other, ec);
    };
    if (target_uses[collisionKey(*target)] > 1 || (exists && std::any_of(written.begin(), written.end(), is_target))) {
      return failed("another file in this export has the same target path");
    }
    if (exists && !std::filesystem::is_regular_file(existing)) {
      return failed("target exists and is not a regular file");
    }
    Outcome outcome = exportVersion(*item.version, log, *target, policy);
    if (outcome.kind == Outcome::Kind::kExported) {
      written.push_back(*target);
    }
    return outcome;
  };

  ExportResult result;
  for (const ExportItem& item : items) {
    Outcome outcome = export_item(item);
    switch (outcome.kind) {
      case Outcome::Kind::kExported:
        result.exported++;
        break;
      case Outcome::Kind::kSkipped:
        result.skipped.push_back(item.name);
        break;
      case Outcome::Kind::kFailed:
        result.failed.push_back({item.name, std::move(outcome.reason)});
        break;
    }
  }
  return result;
}

}  // namespace pj_drone::ardupilot
