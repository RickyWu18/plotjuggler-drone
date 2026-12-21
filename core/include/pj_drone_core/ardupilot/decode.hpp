// SPDX-License-Identifier: MIT

#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "pj_drone_core/ardupilot/collectors/mode_collector.hpp"
#include "pj_drone_core/ardupilot/log_metadata.hpp"
#include "pj_drone_core/ardupilot/prescan.hpp"
#include "pj_drone_core/ardupilot/topic_sink.hpp"
#include "pj_drone_core/ardupilot/walk/collector.hpp"
#include "pj_drone_core/ardupilot/walk/walk.hpp"

namespace pj_drone::ardupilot {

struct DecodeOptions {
  bool hash_instance = false;
  bool use_gps_time = false;  // falls back to the boot clock when the log has no valid GPS time
  ModeOverrides mode_overrides;
  const LogMetadata* log_metadata = nullptr;  // must outlive decode()
  ProgressFn progress;
};

struct DecodeResult {
  Status status = Status::kOk;
  uint64_t samples = 0;
  size_t topics = 0;
  size_t series = 0;
  std::optional<int64_t> last_boot_ns;
  // A sample's timestamp_ns is its boot_ns + time_offset_ns. Pass it to the collectors' take() so their rows share
  // the samples' clock.
  int64_t time_offset_ns = 0;
  // Points into DecodeOptions::mode_overrides or the built-in tables.
  const ModeOverride* mode_table = nullptr;
};

// `info` must come from prescan() of the same bytes, so units, scales and instance columns are final before the first
// row and nothing waits for the end of the log. A row without TimeUS takes the time of the last row that had one.
DecodeResult decode(
    ByteSpan log, const PrescanResult& info, const DecodeOptions& options, TopicSink& sink,
    const std::vector<Collector*>& collectors = {});

}  // namespace pj_drone::ardupilot
