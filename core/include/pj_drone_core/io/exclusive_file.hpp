// SPDX-License-Identifier: MIT

#pragma once

#include <cstdio>
#include <filesystem>

namespace pj_drone::io {

/// Creates `path` for binary writing. Returns nullptr if anything, a dangling symbolic link included, is already there
/// or the file cannot be created. The caller closes it with std::fclose().
std::FILE* createExclusive(const std::filesystem::path& path);

}  // namespace pj_drone::io
