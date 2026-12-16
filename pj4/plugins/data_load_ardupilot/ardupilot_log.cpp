// SPDX-License-Identifier: MIT

#include "ardupilot_log.hpp"

#include <pj_base/builtin/log_codec.hpp>
#include <string>

namespace ardupilot_detail {

PJ::sdk::Log::Level logLevelOf(int mav_severity) {
  using Level = PJ::sdk::Log::Level;
  switch (mav_severity) {
    case 0:  // emergency
    case 1:  // alert
    case 2:  // critical
      return Level::kFatal;
    case 3:
      return Level::kError;
    case 4:
      return Level::kWarning;
    case 7:
      return Level::kDebug;
    default:  // notice, info, and a severity the log did not give
      return Level::kInfo;
  }
}

PJ::sdk::Log toLog(const pj_drone::ardupilot_new::LogMessage& message) {
  PJ::sdk::Log log;
  log.timestamp_ns = message.timestamp_ns;
  log.level = logLevelOf(message.severity);
  log.message = message.message;
  return log;
}

PJ::Status publishLogs(
    const PJ::sdk::SourceObjectWriteHostView& object_host,
    const std::vector<pj_drone::ardupilot_new::LogMessage>& messages) {
  if (messages.empty()) {
    return PJ::okStatus();
  }
  const auto topic = object_host.registerTopic(std::string(kLogTopic), PJ::sdk::BuiltinObjectType::kLog);
  if (!topic) {
    return PJ::unexpected(topic.error());
  }
  for (const pj_drone::ardupilot_new::LogMessage& message : messages) {
    const PJ::sdk::Log log = toLog(message);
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
