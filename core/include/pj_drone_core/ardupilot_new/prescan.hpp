// SPDX-License-Identifier: MIT

#pragma once

#include "pj_drone_core/ardupilot_new/common/log_info.hpp"
#include "pj_drone_core/ardupilot_new/common/types.hpp"

namespace pj_drone::ardupilot_new {

/// Walks the log once and builds its LogInfo: every message's schema (name, labels, formats, units, scales), the
/// instances each message has, the GPS time offset, the vehicle and per-message row counts and time range.
///
/// Message payloads are only read where they carry this information (FMT, UNIT, MULT, FMTU, VER, MSG, GPS, the time and
/// instance column of data rows); everything else is stepped over by its declared length. UNIT / MULT / FMTU rows may
/// come after data rows: the schemas are final when this returns. A cancelled walk returns what it had read, with
/// LogInfo::status == kCancelled.
LogInfo prescan(ByteSpan log, const ScanOptions& options = {});

}  // namespace pj_drone::ardupilot_new
