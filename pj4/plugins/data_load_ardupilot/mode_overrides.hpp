// SPDX-License-Identifier: MIT

#pragma once

#include <filesystem>

#include "pj_drone_core/ardupilot_new/tools/mode_tools.hpp"

namespace ardupilot_detail {

/// Reads the user's mode-name file with pj_drone::ardupilot_new::parseModeFile (JSON or a MAVLink `ardupilotmega.xml`,
/// picked from the content; the formats are described there). Each entry is a complete mode enum that replaces the
/// built-in tables for the logs it matches. A file that cannot be opened or read is rejected with an error.
pj_drone::ardupilot_new::ModeOverridesResult loadModeOverrides(const std::filesystem::path& path);

}  // namespace ardupilot_detail
