// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "pj_drone_core/ardupilot_new/collectors/mode_collector.hpp"
#include "pj_drone_core/ardupilot_new/log_metadata.hpp"
#include "pj_drone_core/ardupilot_new/prescan.hpp"
#include "pj_drone_core/ardupilot_new/topic_sink.hpp"
#include "pj_drone_core/ardupilot_new/walk/collector.hpp"
#include "pj_drone_core/ardupilot_new/walk/walk.hpp"

namespace pj_drone::ardupilot_new {

struct DecodeOptions {
  bool hash_instance = false;  // "GPS/#0" instead of "GPS/0"
  bool use_gps_time =
      false;  // UTC timestamps when the log has a valid GPS time (PrescanResult::gps_offset_ns), else boot clock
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
  /// TimeUS of the last delivered row that had one, on the boot clock; nullopt when none had.
  std::optional<int64_t> last_time_ns;
  /// What was added to every sample's boot-clock time: the GPS offset with DecodeOptions::use_gps_time, else 0. Give it
  /// to the collectors' take() so their rows are on the samples' clock.
  int64_t time_offset_ns = 0;
  /// The table that named the MODE rows (resolveModeOverride() of DecodeOptions::mode_overrides and the log's vehicle);
  /// null when none applies. Give it to ModeCollector::take() so its names are the samples'. Points into the
  /// DecodeOptions' mode_overrides or the built-in tables: valid while those options are.
  const ModeOverride* mode_table = nullptr;
};

/// Walks the log once and delivers every row to `sink`. `info` must come from prescan() of the same bytes: it gives
/// the final units, scales and instance columns, so nothing has to wait for the end of the log. A topic (a message, or
/// one instance of a message with instances) is declared at its first row. A row without a TimeUS column takes the time
/// of the last data row that had one. A cancelled decode keeps what was delivered; a sink that returns false from
/// append() ends it with kFailed.
///
/// `collectors` take part in the same walk, after the sink's own: the rows of the messages they want are handed to them
/// as well (for example a MessageCollector, to gather the messages for markers without another pass). A collector that
/// returns Action::kStop ends the decode with kStopped.
DecodeResult decode(
    ByteSpan log, const PrescanResult& info, const DecodeOptions& options, TopicSink& sink,
    const std::vector<Collector*>& collectors = {});

}  // namespace pj_drone::ardupilot_new
