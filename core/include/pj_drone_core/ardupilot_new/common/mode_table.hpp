// SPDX-License-Identifier: MIT

#pragma once

#include <map>
#include <optional>
#include <string>
#include <vector>

#include "pj_drone_core/ardupilot_new/common/vehicle.hpp"

namespace pj_drone::ardupilot_new {

/// A complete mode enum: the names of the custom-mode numbers (the MODE message's Mode field) of the logs it matches.
/// The built-in tables are such entries, one per vehicle; a user supplied entry (for custom firmware, or for logs whose
/// vehicle sources disagree) is looked at before them. A log is named by exactly one entry as a whole, never a mix, so
/// a mode the entry does not list stays unnamed.
struct ModeOverride {
  std::optional<VehicleType> vehicle;  // when set, only logs of this vehicle match (kHeli counts as kCopter)
  std::string match;                   // a case-insensitive substring of VehicleInfo::firmware; empty matches any log
  std::map<int, std::string> modes;    // mode number -> name: the whole enum
};
using ModeOverrides = std::vector<ModeOverride>;

/// The first entry of `overrides` that applies to `info`; null when none does. The pointer points into `overrides`.
const ModeOverride* findModeOverride(const ModeOverrides& overrides, const VehicleInfo& info);

/// The built-in tables: one entry per vehicle that has a mode enum in the MAVLink dialect (Copter, Plane, Rover, Sub,
/// Tracker; Heli uses Copter's). Blimp and AP_Periph have none. Generated at build time by
/// core/scripts/gen_mode_tables.py.
const ModeOverrides& builtinModeOverrides();

/// The entry that names the log `info`: the first of `user` that applies, else the built-in one of the vehicle; null
/// when there is none (vehicle unknown or in conflict, or without a table). Points into `user` or the built-in tables.
const ModeOverride* resolveModeOverride(const ModeOverrides& user, const VehicleInfo& info);

/// The text shown for `mode`: its name in `entry`, or "Unknown(<mode>)" when `entry` is null or lacks it.
std::string modeLabel(const ModeOverride* entry, int mode);

}  // namespace pj_drone::ardupilot_new
