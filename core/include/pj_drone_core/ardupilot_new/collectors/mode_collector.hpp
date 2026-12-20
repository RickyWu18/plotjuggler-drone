// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "pj_drone_core/ardupilot_new/collectors/vehicle_collector.hpp"
#include "pj_drone_core/ardupilot_new/walk/collector.hpp"
#include "pj_drone_core/ardupilot_new/walk/field_binding.hpp"

namespace pj_drone::ardupilot_new {

/// A complete mode enum: the names of the custom-mode numbers (the MODE message's Mode field) of the logs it matches.
/// The built-in tables are such entries, one per vehicle; a user supplied entry (for custom firmware, or for logs whose
/// vehicle sources disagree) is looked at before them. A log is named by exactly one entry as a whole, never a mix, so
/// a mode the entry does not list stays unnamed.
struct ModeOverride {
  std::optional<VehicleType> vehicle;  // when set, only logs of this vehicle match (kHeli counts as kCopter)
  std::string match;                   // a case-insensitive substring of VehicleInfo::firmware; empty matches any log
  std::map<int, std::string> modes;    // mode number -> name: the whole enum

  /// True when this entry names the log `info`: its vehicle (if set) is the log's, with Heli counting as Copter, and
  /// its `match` (if not empty) is found in the log's firmware string, ignoring case.
  bool appliesTo(const VehicleInfo& info) const;
};
using ModeOverrides = std::vector<ModeOverride>;

/// The entry that names the log `info`: the first of `user` that applies, else the built-in one of the vehicle; null
/// when there is none (vehicle unknown or in conflict, or without a table). Points into `user` or the built-in tables.
///
/// The built-in tables have one entry per vehicle that has a mode enum in the MAVLink dialect (Copter, Plane, Rover,
/// Sub, Tracker). Blimp and AP_Periph have none. They are generated at build time by core/scripts/gen_mode_tables.py.
const ModeOverride* resolveModeOverride(const ModeOverrides& user, const VehicleInfo& info);

/// The text shown for `mode`: its name in `entry`, or "Unknown(<mode>)" when `entry` is null or lacks it.
std::string modeLabel(const ModeOverride* entry, int mode);

/// One MODE row of the log with its resolved name.
struct ModeChange {
  int64_t timestamp_ns = 0;  // boot clock, plus the offset given to ModeCollector::take()
  int mode = 0;
  int reason = -1;   // the log's "Rsn" field; -1 when the message has none
  std::string name;  // modeLabel() of `mode` for the table given to ModeCollector::take()
};

/// MODE: the mode changes, in log order. A MODE message without a TimeUS column is not collected.
class ModeCollector final : public Collector {
 public:
  bool wants(const MessageLayout& layout) override {
    return layout.time_field >= 0 && bindAll(layout, mode_, reason_);
  }
  Action onRow(const RowView& row) override;

  /// The changes, once the walk has ended, with `time_offset_ns` added to their boot-clock time (the log's GPS offset
  /// for UTC) and named by `table` (DecodeResult::mode_table after a decode, else resolveModeOverride() of the log's
  /// vehicle; null names them by number). Empties this collector.
  std::vector<ModeChange> take(int64_t time_offset_ns, const ModeOverride* table);

 private:
  FieldBinding<uint8_t> mode_{"MODE.Mode"};
  FieldBinding<std::optional<uint8_t>> reason_{"MODE.Rsn"};
  std::vector<ModeChange> changes_;
};

}  // namespace pj_drone::ardupilot_new
