// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>
#include <optional>
#include <vector>

#include "pj_drone_core/ardupilot/walk/collector.hpp"
#include "pj_drone_core/ardupilot/walk/field_binding.hpp"

namespace pj_drone::ardupilot {

struct ArmChange {
  int64_t time_ns = 0;  // boot clock plus the offset given to take()
  bool armed = false;
  uint32_t checks = 0;
  bool forced = false;
  int method = -1;  // AP_Arming::Method
};

class ArmCollector final : public Collector {
 public:
  bool wants(const MessageLayout& layout) override {
    return layout.time_field >= 0 && bindAll(layout, state_, checks_, forced_, method_);
  }
  Action onRow(const RowView& row) override;

  std::vector<ArmChange> take(int64_t time_offset_ns = 0);

 private:
  FieldBinding<int64_t> state_{"ARM.ArmState"};
  FieldBinding<std::optional<int64_t>> checks_{"ARM.ArmChecks"};
  FieldBinding<std::optional<int64_t>> forced_{"ARM.Forced"};
  FieldBinding<std::optional<int64_t>> method_{"ARM.Method"};
  std::vector<ArmChange> changes_;
};

}  // namespace pj_drone::ardupilot
