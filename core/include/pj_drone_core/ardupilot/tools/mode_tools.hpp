// SPDX-License-Identifier: MIT

#pragma once

#include <string>
#include <string_view>

#include "pj_drone_core/ardupilot/collectors/mode_collector.hpp"

namespace pj_drone::ardupilot {

struct ModeOverridesResult {
  ModeOverrides overrides;
  std::string error;  // the whole file is rejected on the first problem
};

// Content starting with '<' is a MAVLink ardupilotmega.xml, named by the same rule as the built-in tables
// (core/scripts/gen_mode_tables.py). Anything else is JSON:
//   { "firmwares": [ { "match": "MyBuild", "modes": { "0": "STABILIZE", "5": "LOITER" } } ] }
// where `match` is searched for in the log's firmware string.
ModeOverridesResult parseModeFile(std::string_view content);

}  // namespace pj_drone::ardupilot
