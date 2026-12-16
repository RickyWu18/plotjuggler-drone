// SPDX-License-Identifier: MIT

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string_view>
#include <vector>

#include "pj_drone_core/ardupilot_new/common/schema.hpp"
#include "pj_drone_core/ardupilot_new/common/types.hpp"
#include "pj_drone_core/ardupilot_new/common/vehicle.hpp"

namespace pj_drone::ardupilot_new {

/// What one walk over the log (prescan(), or extract() later) learns about it as a whole. Everything decode() needs
/// to declare its topics before the first row is read.
struct LogInfo {
  LogInfo() {
    index_by_id.fill(-1);
  }

  Status status = Status::kOk;
  std::vector<MessageSchema> messages;   // in the order the log defines them
  std::array<int16_t, 256> index_by_id;  // message id -> index into `messages`; -1 when the log never defines it

  VehicleInfo vehicle;
  /// Offset from the boot clock to UTC, from the first GPS row with a valid GPS time; nullopt when the log has none.
  std::optional<int64_t> gps_offset_ns;

  /// TimeUS of the last data row of the log that has one, on the boot clock (no GPS offset); 0 when none has. The end
  /// of the log's time axis, for views that need to close an open interval there.
  int64_t last_time_ns = 0;

  uint64_t packet_count = 0;   // packets that were read as rows (FMT excluded)
  uint64_t skipped_bytes = 0;  // bytes passed over while looking for the next packet header
  uint32_t fmt_conflicts = 0;  // FMT rows that redefine an id differently; the first definition is kept

  const MessageSchema* find(uint8_t id) const {
    const int16_t index = index_by_id[id];
    return index < 0 ? nullptr : &messages[static_cast<size_t>(index)];
  }

  /// The first message with this name; null when there is none.
  const MessageSchema* find(std::string_view name) const {
    for (const MessageSchema& message : messages) {
      if (message.name == name) {
        return &message;
      }
    }
    return nullptr;
  }
};

}  // namespace pj_drone::ardupilot_new
