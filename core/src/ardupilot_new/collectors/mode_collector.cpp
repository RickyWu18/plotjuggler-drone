// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/collectors/mode_collector.hpp"

#include <algorithm>
#include <cctype>
#include <initializer_list>
#include <string_view>
#include <utility>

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

const ModeOverrides& builtinModeOverrides() {
  // One entry per vehicle with a mode enum in the MAVLink ardupilotmega.xml dialect (Blimp and AP_Periph have none),
  // generated at build time by core/scripts/gen_mode_tables.py (see core/CMakeLists.txt).
  static const ModeOverrides kTables = {
#include "pj_drone_mode_tables.inc"
  };
  return kTables;
}

}  // namespace

bool ModeOverride::appliesTo(const VehicleInfo& info) const {
  if (vehicle && vehicleFamily(*vehicle) != vehicleFamily(info.type)) {
    return false;
  }
  return containsIgnoreCase(info.firmware, match);
}

const ModeOverride* resolveModeOverride(const ModeOverrides& user, const VehicleInfo& info) {
  for (const ModeOverrides* table : {&user, &builtinModeOverrides()}) {
    for (const ModeOverride& entry : *table) {
      if (entry.appliesTo(info)) {
        return &entry;
      }
    }
  }
  return nullptr;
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

Action ModeCollector::onRow(const RowView& row) {
  ModeChange change;
  change.timestamp_ns = *row.timeNs();
  change.mode = mode_.read(row);
  if (const std::optional<uint8_t> reason = reason_.read(row)) {
    change.reason = *reason;
  }
  changes_.push_back(std::move(change));  // named in take(), once the vehicle is known
  return Action::kContinue;
}

std::vector<ModeChange> ModeCollector::take(int64_t time_offset_ns, const ModeOverride* table) {
  std::vector<ModeChange> out = std::exchange(changes_, {});
  for (ModeChange& change : out) {
    change.timestamp_ns += time_offset_ns;
    change.name = modeLabel(table, change.mode);
  }
  return out;
}

}  // namespace pj_drone::ardupilot_new
