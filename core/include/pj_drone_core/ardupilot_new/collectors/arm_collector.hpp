// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "pj_drone_core/ardupilot_new/walk/collector.hpp"
#include "pj_drone_core/ardupilot_new/walk/field_binding.hpp"

namespace pj_drone::ardupilot_new {

/// One ARM row of the log: the arming state after the change.
struct ArmChange {
  int64_t timestamp_ns = 0;  // boot clock, plus the offset given to ArmCollector::take()
  bool armed = false;        // the log's "ArmState"
  uint32_t checks = 0;       // "ArmChecks": the arming-check bitmask in force
  bool forced = false;       // "Forced": armed or disarmed by force, bypassing the checks
  int method = -1;           // "Method": what triggered the change (AP_Arming::Method); -1 when the log has none
};

/// ARM: the arming changes, in log order. An ARM message without a TimeUS column is not collected.
class ArmCollector final : public Collector {
 public:
  bool wants(const MessageLayout& layout) override {
    return layout.time_field >= 0 && bindAll(layout, state_, checks_, forced_, method_);
  }
  Action onRow(const RowView& row) override;

  /// The changes, once the walk has ended, with `time_offset_ns` added to their boot-clock time (the log's GPS offset
  /// for UTC). Empties this collector.
  std::vector<ArmChange> take(int64_t time_offset_ns = 0);

 private:
  FieldBinding<double> state_{"ARM.ArmState"};
  FieldBinding<std::optional<double>> checks_{"ARM.ArmChecks"};
  FieldBinding<std::optional<double>> forced_{"ARM.Forced"};
  FieldBinding<std::optional<double>> method_{"ARM.Method"};
  std::vector<ArmChange> changes_;
};

}  // namespace pj_drone::ardupilot_new
