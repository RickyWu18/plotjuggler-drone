// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot/collectors/message_collector.hpp"

#include <cstdio>
#include <utility>

namespace pj_drone::ardupilot {

std::string LogMessage::formatTimestamp() const {
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.6f", seconds());
  return buf;
}

Action MessageCollector::onRow(const RowView& row) {
  const std::string_view text = text_.read(row);
  if (!text.empty()) {
    const std::optional<int64_t> severity = severity_.read(row);
    messages_.push_back({*row.timeNs(), std::string(text), severity ? static_cast<int>(*severity) : -1});
  }
  return Action::kContinue;
}

std::vector<LogMessage> MessageCollector::take(int64_t time_offset_ns) {
  std::vector<LogMessage> out = std::exchange(messages_, {});
  for (LogMessage& message : out) {
    message.timestamp_ns += time_offset_ns;
  }
  return out;
}

}  // namespace pj_drone::ardupilot
