// SPDX-License-Identifier: MIT

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string_view>
#include <utility>
#include <vector>

#include "pj_drone_core/ardupilot_new/collectors/message_info_collector.hpp"
#include "pj_drone_core/ardupilot_new/collectors/vehicle_collector.hpp"
#include "pj_drone_core/ardupilot_new/walk/walk.hpp"

namespace pj_drone::ardupilot_new {

struct ScanOptions {
  ProgressFn progress;
};

/// What prescan() learns about the log as a whole: what decode() needs to know before its first row is read (the final
/// units and scales, the instance columns, the GPS time offset and the vehicle).
class PrescanResult {
 public:
  PrescanResult() {
    index_.fill(-1);
  }

  Status status = Status::kOk;
  VehicleInfo vehicle;
  /// Offset from the boot clock to UTC, from the first GPS row with a valid GPS time; nullopt when the log has none.
  std::optional<int64_t> gps_offset_ns;
  uint64_t rows = 0;           // packets read as rows (FMT excluded)
  uint64_t skipped_bytes = 0;  // bytes passed over while looking for the next packet header
  uint32_t fmt_conflicts = 0;  // valid FMT rows that redefine an id differently; the first definition is kept
  uint32_t fmt_errors = 0;     // FMT rows that give no layout; their id waits for a valid FMT row

  /// In the order the log defines them.
  const std::vector<MessageInfo>& messages() const {
    return messages_;
  }
  const MessageInfo* find(uint8_t id) const {
    const int16_t index = index_[id];
    return index < 0 ? nullptr : &messages_[static_cast<size_t>(index)];
  }
  /// The first message with this name; null when there is none.
  const MessageInfo* find(std::string_view name) const {
    for (const MessageInfo& message : messages_) {
      if (message.layout.name == name) {
        return &message;
      }
    }
    return nullptr;
  }

  /// Appends a message; its layout's id must not be in the result yet.
  void add(MessageInfo message) {
    index_[message.layout.id] = static_cast<int16_t>(messages_.size());
    messages_.push_back(std::move(message));
  }

 private:
  std::vector<MessageInfo> messages_;
  std::array<int16_t, 256> index_;
};

/// Walks the log once and builds its PrescanResult: every message's layout, the units, scales and delivered types of
/// its fields, its instance column, the GPS time offset and the vehicle. Only the UNIT, MULT, FMTU, VER, MSG and GPS
/// rows are read: whether a message has rows, and which instances, is decode()'s business.
///
/// UNIT / MULT / FMTU rows may come after data rows: units, scales and instance columns are final when this returns. A
/// cancelled walk returns what it had read, with PrescanResult::status == kCancelled.
PrescanResult prescan(ByteSpan log, const ScanOptions& options = {});

}  // namespace pj_drone::ardupilot_new
