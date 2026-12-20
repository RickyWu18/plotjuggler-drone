// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/collectors/arm_collector.hpp"

#include <utility>

namespace pj_drone::ardupilot_new {

Action ArmCollector::onRow(const RowView& row) {
  ArmChange change;
  change.timestamp_ns = *row.timeNs();
  change.armed = state_.read(row) != 0.0;
  if (const std::optional<double> checks = checks_.read(row)) {
    change.checks = static_cast<uint32_t>(*checks);
  }
  if (const std::optional<double> forced = forced_.read(row)) {
    change.forced = *forced != 0.0;
  }
  if (const std::optional<double> method = method_.read(row)) {
    change.method = static_cast<int>(*method);
  }
  changes_.push_back(change);
  return Action::kContinue;
}

std::vector<ArmChange> ArmCollector::take(int64_t time_offset_ns) {
  std::vector<ArmChange> out = std::exchange(changes_, {});
  for (ArmChange& change : out) {
    change.timestamp_ns += time_offset_ns;
  }
  return out;
}

}  // namespace pj_drone::ardupilot_new
