// SPDX-License-Identifier: MIT

#pragma once

#include <pj_base/builtin/log.hpp>
#include <pj_base/sdk/data_source_host_views.hpp>
#include <string_view>
#include <vector>

#include "pj_drone_core/ardupilot/parser.hpp"

namespace ardupilot_detail {

/// Object topics under "_views/" hold what the plugin derives from the log for a widget to show (not curves). The MSG
/// messages go to "_views/messages", for PlotJuggler's Log widget.
inline constexpr std::string_view kLogTopic = "_views/messages";

/// MAV_SEVERITY (0 emergency .. 7 debug) as a Log level. Notice and info are both Info. A message the log gave no
/// severity for (-1) is Info too.
PJ::sdk::Log::Level logLevelOf(int mav_severity);

/// One Log per MSG message. `source` and `category` are left empty: the log says neither.
std::vector<PJ::sdk::Log> buildLogs(const std::vector<pj_drone::ardupilot::LogMessage>& messages);

/// Registers the topic and pushes one Log object per message. Does nothing for an empty list. Returns the first error.
PJ::Status publishLogs(const PJ::sdk::SourceObjectWriteHostView& object_host, const std::vector<PJ::sdk::Log>& logs);

}  // namespace ardupilot_detail
