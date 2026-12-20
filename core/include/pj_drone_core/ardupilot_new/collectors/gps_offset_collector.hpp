// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>
#include <optional>

#include "pj_drone_core/ardupilot_new/walk/collector.hpp"
#include "pj_drone_core/ardupilot_new/walk/field_binding.hpp"

namespace pj_drone::ardupilot_new {

/// GPS: the offset from the boot clock to UTC, from the first row with a 3D fix and a GPS time.
class GpsOffsetCollector final : public Collector {
 public:
  bool wants(const MessageLayout& layout) override {
    return layout.time_field >= 0 && bindAll(layout, status_, ms_, week_);
  }
  Action onRow(const RowView& row) override;

  std::optional<int64_t> offset() const {
    return offset_ns_;
  }

 private:
  FieldBinding<uint8_t> status_{"GPS.Status"};
  FieldBinding<uint32_t> ms_{"GPS.GMS"};
  FieldBinding<uint16_t> week_{"GPS.GWk"};
  std::optional<int64_t> offset_ns_;
};

}  // namespace pj_drone::ardupilot_new
