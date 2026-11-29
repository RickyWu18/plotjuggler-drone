// SPDX-License-Identifier: MIT

#include "ardupilot_log.hpp"

#include <pj_base/builtin/log_codec.hpp>
#include <string>

namespace ardupilot_detail {

PJ::sdk::Log::Level logLevelOf(int mav_severity) {
  using Level = PJ::sdk::Log::Level;
  if (mav_severity < 0 || mav_severity > 7) {
    return Level::kInfo;
  }
  if (mav_severity <= 2) {
    return Level::kFatal;
  }
  if (mav_severity == 3) {
    return Level::kError;
  }
  if (mav_severity == 4) {
    return Level::kWarning;
  }
  if (mav_severity == 7) {
    return Level::kDebug;
  }
  return Level::kInfo;
}

std::vector<PJ::sdk::Log> buildLogs(const std::vector<pj_drone::ardupilot::LogMessage>& messages) {
  std::vector<PJ::sdk::Log> logs;
  logs.reserve(messages.size());
  for (const pj_drone::ardupilot::LogMessage& message : messages) {
    PJ::sdk::Log log;
    log.timestamp_ns = message.timestamp_ns;
    log.level = logLevelOf(message.severity);
    log.message = message.message;
    logs.push_back(std::move(log));
  }
  return logs;
}

PJ::Status publishLogs(const PJ::sdk::SourceObjectWriteHostView& object_host, const std::vector<PJ::sdk::Log>& logs) {
  if (logs.empty()) {
    return PJ::okStatus();
  }
  const auto topic = object_host.registerTopic(std::string(kLogTopic), PJ::sdk::BuiltinObjectType::kLog);
  if (!topic) {
    return PJ::unexpected(topic.error());
  }
  for (const PJ::sdk::Log& log : logs) {
    const std::vector<uint8_t> bytes = PJ::serializeLog(log);
    const auto pushed = object_host.pushOwned(
        *topic, PJ::Timestamp{log.timestamp_ns}, PJ::Span<const uint8_t>(bytes.data(), bytes.size()));
    if (!pushed) {
      return PJ::unexpected(pushed.error());
    }
  }
  return PJ::okStatus();
}

}  // namespace ardupilot_detail
