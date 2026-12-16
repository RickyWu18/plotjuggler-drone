// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "pj_drone_core/ardupilot_new/collector.hpp"
#include "pj_drone_core/ardupilot_new/common/log_info.hpp"
#include "pj_drone_core/ardupilot_new/common/log_metadata.hpp"
#include "pj_drone_core/ardupilot_new/common/mode_table.hpp"
#include "pj_drone_core/ardupilot_new/common/types.hpp"
#include "pj_drone_core/ardupilot_new/topic_sink.hpp"

namespace pj_drone::ardupilot_new {

struct DecodeOptions {
  bool hash_instance = false;  // "GPS/#0" instead of "GPS/0"
  bool use_gps_time =
      false;  // UTC timestamps when the log has a valid GPS time (LogInfo::gps_offset_ns), else boot clock
  ModeOverrides mode_overrides;  // complete mode enums; the first one matching the log replaces the built-in tables
  /// Describes the topics instead of the built-in metadata of the log's vehicle. Must outlive the decode() call.
  const LogMetadata* log_metadata = nullptr;
  ProgressFn progress;
};

struct DecodeResult {
  Status status = Status::kOk;
  uint64_t samples = 0;  // values delivered (rows times fields)
  size_t topics = 0;
  size_t series = 0;  // fields declared over all topics: what a host shows as separate curves
};

/// Walks the log once and delivers every row to `sink`. `info` must come from prescan() of the same bytes: it names
/// every topic (a message with rows, one topic per instance), so all topics are declared before the first sample and
/// nothing has to wait for the end of the log. A cancelled decode keeps what was delivered; a sink that returns false
/// from append() ends it with kSinkError.
///
/// `collectors` take part in the same walk: the rows of the messages they subscribed to are handed to them as well (for
/// example BuiltinCollectors, to gather the messages and mode changes for markers without another pass). A collector
/// that returns Action::kStopAll ends the decode with kStopped.
DecodeResult decode(
    ByteSpan log, const LogInfo& info, const DecodeOptions& options, TopicSink& sink,
    const std::vector<Collector*>& collectors = {});

}  // namespace pj_drone::ardupilot_new
