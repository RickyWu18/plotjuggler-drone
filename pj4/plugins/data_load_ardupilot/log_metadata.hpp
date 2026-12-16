// SPDX-License-Identifier: MIT

#pragma once

#include <filesystem>
#include <string>
#include <string_view>

#include "pj_drone_core/ardupilot_new/common/log_metadata.hpp"

namespace ardupilot_detail {

struct LogMetadataResult {
  pj_drone::ardupilot_new::LogMetadata metadata;
  std::string error;  // empty on success; the whole document is rejected on the first problem
};

/// Reads a LogMessages document (the upstream LogMessages.json / .xml; the built-in copy of the vehicle is
/// pj_drone::ardupilot_new::builtinLogMetadata in core). The format is picked from the content: text starting with '<'
/// is XML, anything else JSON. Both carry `firmware.git_sha` (optional here) and a list of messages with a name, a
/// description and fields. Unknown keys are ignored. Rejected as a whole: not parsable, no message list, no messages,
/// or a message or field without a name.
LogMetadataResult parseLogMetadata(std::string_view text);
LogMetadataResult loadLogMetadata(const std::filesystem::path& path);

}  // namespace ardupilot_detail
