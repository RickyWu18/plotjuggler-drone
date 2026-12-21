// SPDX-License-Identifier: MIT

#pragma once

#include <filesystem>
#include <string>
#include <string_view>

#include "pj_drone_core/ardupilot/log_metadata.hpp"

namespace ardupilot_detail {

struct LogMetadataResult {
  pj_drone::ardupilot::LogMetadata metadata;
  std::string error;  // the whole document is rejected on the first problem
};

// Upstream LogMessages.json or .xml; content starting with '<' is XML.
LogMetadataResult parseLogMetadata(std::string_view text);
LogMetadataResult loadLogMetadata(const std::filesystem::path& path);

}  // namespace ardupilot_detail
