// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "pj_drone_core/ardupilot_new/collector.hpp"
#include "pj_drone_core/ardupilot_new/collectors/builtin_collectors.hpp"
#include "pj_drone_core/ardupilot_new/common/log_info.hpp"
#include "pj_drone_core/ardupilot_new/common/types.hpp"

namespace pj_drone::ardupilot_new {

/// What extract() works from: the built-in collections to gather (see CollectOptions) and a progress callback.
struct ExtractOptions : CollectOptions {
  ProgressFn progress;
};

struct ExtractResult {
  LogInfo info;  // what prescan() would have returned: LogInfo::status tells how the walk ended
  Extracted data;
};

/// Walks the log once and does what prescan() does, plus gathers `options.want` and feeds the rows `custom` subscribed
/// to. The built-in collectors and the custom ones share the walk: the log is read once, whatever is asked for.
///
/// A custom collector that returns Action::kStopAll ends the walk early (status kStopped): `info` is then only what the
/// log said until that row.
ExtractResult extract(ByteSpan log, const ExtractOptions& options, const std::vector<Collector*>& custom = {});

}  // namespace pj_drone::ardupilot_new
