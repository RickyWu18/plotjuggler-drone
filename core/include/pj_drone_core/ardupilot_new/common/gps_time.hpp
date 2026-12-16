// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>

namespace pj_drone::ardupilot_new {

/// GPS time minus UTC, in whole seconds, at `gps_seconds` (seconds since the GPS epoch 1980-01-06). Taken from the
/// IERS leap-second list (0 before 1981-07-01, 18 since 2017-01-01).
int leapSecondsAtGps(int64_t gps_seconds);

/// The GPS time of `week` / `ms_of_week` as nanoseconds since the Unix epoch (UTC).
int64_t gpsToUnixNs(uint16_t week, uint32_t ms_of_week);

}  // namespace pj_drone::ardupilot_new
