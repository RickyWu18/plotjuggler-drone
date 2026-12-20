// SPDX-License-Identifier: MIT

#pragma once

#include <string>
#include <string_view>

#include "pj_drone_core/ardupilot_new/collectors/mode_collector.hpp"

namespace pj_drone::ardupilot_new {

/// The entries read from a mode file, or why it was rejected.
struct ModeOverridesResult {
  ModeOverrides overrides;
  std::string error;  // empty on success; the whole file is rejected on the first problem and `overrides` stays empty
};

/// Reads a user's mode file. The format is picked from the content: text starting with '<' (after an optional UTF-8
/// BOM and whitespace) is a MAVLink XML, anything else is JSON. A format this build cannot read (no pugixml for
/// XML, no nlohmann_json for JSON; PJ4 builds have both) is rejected with an error. Everything else, the built-in
/// tables included, works without them.
///
/// XML: a MAVLink `ardupilotmega.xml` (from c_library_v2 or any other version). COPTER_MODE, PLANE_MODE, ROVER_MODE,
/// SUB_MODE and TRACKER_MODE each become one entry that applies to logs of that vehicle (Heli uses COPTER_MODE). An
/// entry's name is its <description> with whitespace collapsed, else the enum name without its prefix, the same rule
/// as the built-in tables (core/scripts/gen_mode_tables.py). Enums the file lacks are skipped, but at least one must
/// be present.
///
/// JSON:
///
///   { "firmwares": [
///       { "match": "MyBuild", "modes": { "0": "STABILIZE", "5": "LOITER", "30": "FOO" } } ] }
///
/// `match` (optional, default "") is looked for in the log's firmware string; `modes` (required, not empty) maps a
/// mode number to its name. Unknown keys are ignored.
///
/// Either way a mode number outside 0-255 or a duplicate rejects the file.
ModeOverridesResult parseModeFile(std::string_view content);

}  // namespace pj_drone::ardupilot_new
