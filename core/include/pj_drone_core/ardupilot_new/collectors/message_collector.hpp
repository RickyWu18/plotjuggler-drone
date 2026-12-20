// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "pj_drone_core/ardupilot_new/walk/collector.hpp"
#include "pj_drone_core/ardupilot_new/walk/field_binding.hpp"

namespace pj_drone::ardupilot_new {

struct LogMessage {
  int64_t timestamp_ns = 0;  // boot clock, plus the offset given to MessageCollector::take()
  std::string message;
  int severity = -1;  // MAV_SEVERITY (0 emergency .. 7 debug) when the MSG message carries a Severity field, else -1

  /// Seconds since the clock's zero. The log's clock ticks in microseconds, so this loses nothing.
  double seconds() const {
    return static_cast<double>(timestamp_ns / 1000) * 1e-6;
  }

  /// "%.6f" seconds: the text shown for the time of a log message.
  std::string formatTimestamp() const;
};

/// MSG: the text messages, in log order. A MSG message without a TimeUS column is not collected.
class MessageCollector final : public Collector {
 public:
  bool wants(const MessageLayout& layout) override {
    return layout.time_field >= 0 && bindAll(layout, text_, severity_);
  }
  Action onRow(const RowView& row) override;

  /// The messages, once the walk has ended, with `time_offset_ns` added to their boot-clock time (the log's GPS offset
  /// for UTC). Empties this collector.
  std::vector<LogMessage> take(int64_t time_offset_ns = 0);

 private:
  FieldBinding<std::string_view> text_{"MSG.Message"};
  FieldBinding<std::optional<double>> severity_{"MSG.Severity"};
  std::vector<LogMessage> messages_;
};

}  // namespace pj_drone::ardupilot_new
