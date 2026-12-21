// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "pj_drone_core/ardupilot/collectors/vehicle_collector.hpp"
#include "pj_drone_core/ardupilot/walk/collector.hpp"
#include "pj_drone_core/ardupilot/walk/field_binding.hpp"

namespace pj_drone::ardupilot {

// One entry names a log as a whole, never mixed with another, so a mode the entry does not list stays unnamed.
struct ModeOverride {
  std::optional<VehicleType> vehicle;
  std::string match;  // case-insensitive substring of VehicleInfo::firmware
  std::map<int, std::string> modes;

  bool appliesTo(const VehicleInfo& info) const;
};
using ModeOverrides = std::vector<ModeOverride>;

// User entries are tried before the built-in ones. Points into `user` or the built-in tables.
const ModeOverride* resolveModeOverride(const ModeOverrides& user, const VehicleInfo& info);

std::string modeLabel(const ModeOverride* entry, int mode);

struct ModeChange {
  int64_t time_ns = 0;  // boot clock plus the offset given to take()
  int mode = 0;
  int reason = -1;
  std::string name;
};

class ModeCollector final : public Collector {
 public:
  bool wants(const MessageLayout& layout) override {
    return layout.time_field >= 0 && bindAll(layout, mode_, reason_);
  }
  Action onRow(const RowView& row) override;

  // Naming waits until take() because the table depends on the vehicle, which is only known after the walk.
  std::vector<ModeChange> take(int64_t time_offset_ns, const ModeOverride* table);

 private:
  FieldBinding<uint8_t> mode_{"MODE.Mode"};
  FieldBinding<std::optional<uint8_t>> reason_{"MODE.Rsn"};
  std::vector<ModeChange> changes_;
};

}  // namespace pj_drone::ardupilot
