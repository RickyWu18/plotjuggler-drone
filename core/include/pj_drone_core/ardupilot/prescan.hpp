// SPDX-License-Identifier: MIT

#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string_view>
#include <utility>
#include <vector>

#include "pj_drone_core/ardupilot/collectors/message_info_collector.hpp"
#include "pj_drone_core/ardupilot/collectors/vehicle_collector.hpp"
#include "pj_drone_core/ardupilot/walk/walk.hpp"

namespace pj_drone::ardupilot {

struct ScanOptions {
  ProgressFn progress;
};

class PrescanResult {
 public:
  PrescanResult() {
    index_.fill(-1);
  }

  Status status = Status::kOk;
  VehicleInfo vehicle;
  std::optional<int64_t> gps_offset_ns;  // boot clock to UTC
  uint64_t rows = 0;
  uint64_t skipped_bytes = 0;
  uint32_t fmt_conflicts = 0;
  uint32_t fmt_errors = 0;

  const std::vector<MessageInfo>& messages() const {
    return messages_;
  }
  const MessageInfo* find(uint8_t id) const {
    const int16_t index = index_[id];
    return index < 0 ? nullptr : &messages_[static_cast<size_t>(index)];
  }
  const MessageInfo* find(std::string_view name) const {
    for (const MessageInfo& message : messages_) {
      if (message.layout.name == name) {
        return &message;
      }
    }
    return nullptr;
  }

  void add(MessageInfo message) {
    index_[message.layout.id] = static_cast<int16_t>(messages_.size());
    messages_.push_back(std::move(message));
  }

 private:
  std::vector<MessageInfo> messages_;
  std::array<int16_t, 256> index_;
};

// A separate pass because UNIT / MULT / FMTU rows may come after the data rows they describe, and decode() needs them
// final before its first row.
PrescanResult prescan(ByteSpan log, const ScanOptions& options = {});

}  // namespace pj_drone::ardupilot
