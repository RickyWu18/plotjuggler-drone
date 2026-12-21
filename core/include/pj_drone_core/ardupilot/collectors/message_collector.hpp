// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "pj_drone_core/ardupilot/walk/collector.hpp"
#include "pj_drone_core/ardupilot/walk/field_binding.hpp"

namespace pj_drone::ardupilot {

struct LogMessage {
  int64_t time_ns = 0;  // boot clock plus the offset given to take()
  std::string message;
  int severity = -1;  // MAV_SEVERITY

  // The log ticks in microseconds, so truncating to them loses nothing.
  double seconds() const {
    return static_cast<double>(time_ns / 1000) * 1e-6;
  }

  std::string formatTime() const;
};

class MessageCollector final : public Collector {
 public:
  bool wants(const MessageLayout& layout) override {
    return layout.time_field >= 0 && bindAll(layout, text_, severity_);
  }
  Action onRow(const RowView& row) override;

  std::vector<LogMessage> take(int64_t time_offset_ns = 0);

 private:
  FieldBinding<std::string_view> text_{"MSG.Message"};
  FieldBinding<std::optional<int64_t>> severity_{"MSG.Severity"};
  std::vector<LogMessage> messages_;
};

}  // namespace pj_drone::ardupilot
