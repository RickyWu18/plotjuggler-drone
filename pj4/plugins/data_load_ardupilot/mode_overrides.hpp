// SPDX-License-Identifier: MIT

#pragma once

#include <filesystem>

#include "pj_drone_core/ardupilot/tools/mode_tools.hpp"

namespace ardupilot_detail {

// Formats: see pj_drone::ardupilot::parseModeFile.
pj_drone::ardupilot::ModeOverridesResult loadModeOverrides(const std::filesystem::path& path);

}  // namespace ardupilot_detail
