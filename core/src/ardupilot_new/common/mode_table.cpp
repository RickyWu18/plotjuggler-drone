// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/common/mode_table.hpp"

#include <algorithm>
#include <cctype>
#include <string_view>

namespace pj_drone::ardupilot_new {

namespace {

// ASCII case-insensitive substring test; an empty needle is found everywhere.
bool containsIgnoreCase(std::string_view haystack, std::string_view needle) {
  if (needle.empty()) {
    return true;
  }
  const auto same = [](char a, char b) {
    return std::tolower(static_cast<unsigned char>(a)) == std::tolower(static_cast<unsigned char>(b));
  };
  return std::search(haystack.begin(), haystack.end(), needle.begin(), needle.end(), same) != haystack.end();
}

}  // namespace

const ModeOverrides& builtinModeOverrides() {
  // One entry per vehicle with a mode enum in the MAVLink ardupilotmega.xml dialect (Blimp and AP_Periph have none),
  // generated at build time by core/scripts/gen_mode_tables.py (see core/CMakeLists.txt).
  static const ModeOverrides kTables = {
#include "pj_drone_mode_tables.inc"
  };
  return kTables;
}

const ModeOverride* findModeOverride(const ModeOverrides& overrides, const VehicleInfo& info) {
  for (const ModeOverride& entry : overrides) {
    if (entry.vehicle && vehicleFamily(*entry.vehicle) != vehicleFamily(info.type)) {
      continue;
    }
    if (containsIgnoreCase(info.firmware, entry.match)) {
      return &entry;
    }
  }
  return nullptr;
}

const ModeOverride* resolveModeOverride(const ModeOverrides& user, const VehicleInfo& info) {
  const ModeOverride* entry = findModeOverride(user, info);
  return entry != nullptr ? entry : findModeOverride(builtinModeOverrides(), info);
}

std::string modeLabel(const ModeOverride* entry, int mode) {
  // One table per log: a mode the table lacks is unknown, not looked up in another one.
  if (entry != nullptr) {
    const auto named = entry->modes.find(mode);
    if (named != entry->modes.end()) {
      return named->second;
    }
  }
  return "Unknown(" + std::to_string(mode) + ")";
}

}  // namespace pj_drone::ardupilot_new
