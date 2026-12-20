// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/collectors/gps_offset_collector.hpp"

namespace pj_drone::ardupilot_new {

namespace {

constexpr uint8_t kGpsFixed3D = 3;  // GPS_OK_FIX_3D
constexpr uint32_t kMsPerWeek = 604800000;
constexpr int64_t kSecondsPerWeek = 604800;
constexpr int64_t kGpsEpochUnixSeconds = 315964800;  // 1980-01-06T00:00:00Z

// Days from 1970-01-01 to a civil date (Howard Hinnant's days_from_civil).
constexpr int64_t daysFromCivil(int64_t y, int64_t m, int64_t d) {
  y -= m <= 2 ? 1 : 0;
  const int64_t era = (y >= 0 ? y : y - 399) / 400;
  const int64_t yoe = y - era * 400;
  const int64_t doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
  const int64_t doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
  return era * 146097 + doe - 719468;
}

constexpr int64_t unixAt(int64_t y, int64_t m, int64_t d) {
  return daysFromCivil(y, m, d) * 86400;
}

// IERS leap seconds: from this UTC day on, GPS time is `gps_minus_utc` seconds ahead of UTC.
struct LeapSecond {
  int64_t utc_unix;
  int gps_minus_utc;
};
constexpr LeapSecond kLeapSeconds[] = {
    {unixAt(1981, 7, 1), 1},  {unixAt(1982, 7, 1), 2},  {unixAt(1983, 7, 1), 3},  {unixAt(1985, 7, 1), 4},
    {unixAt(1988, 1, 1), 5},  {unixAt(1990, 1, 1), 6},  {unixAt(1991, 1, 1), 7},  {unixAt(1992, 7, 1), 8},
    {unixAt(1993, 7, 1), 9},  {unixAt(1994, 7, 1), 10}, {unixAt(1996, 1, 1), 11}, {unixAt(1997, 7, 1), 12},
    {unixAt(1999, 1, 1), 13}, {unixAt(2006, 1, 1), 14}, {unixAt(2009, 1, 1), 15}, {unixAt(2012, 7, 1), 16},
    {unixAt(2015, 7, 1), 17}, {unixAt(2017, 1, 1), 18},
};

// GPS time minus UTC, in whole seconds, at `gps_seconds` (seconds since the GPS epoch).
int leapSecondsAtGps(int64_t gps_seconds) {
  int result = 0;
  for (const LeapSecond& leap : kLeapSeconds) {
    // At the start of the day the new offset takes effect, GPS time reads UTC + the new offset.
    if (gps_seconds + kGpsEpochUnixSeconds >= leap.utc_unix + leap.gps_minus_utc) {
      result = leap.gps_minus_utc;
    }
  }
  return result;
}

// The GPS time of `week` / `ms_of_week` as nanoseconds since the Unix epoch (UTC).
int64_t gpsToUnixNs(uint16_t week, uint32_t ms_of_week) {
  const int64_t gps_seconds = int64_t{week} * kSecondsPerWeek + int64_t{ms_of_week} / 1000;
  const int64_t unix_seconds = kGpsEpochUnixSeconds + gps_seconds - leapSecondsAtGps(gps_seconds);
  return unix_seconds * 1'000'000'000 + int64_t{ms_of_week % 1000} * 1'000'000;
}

}  // namespace

Action GpsOffsetCollector::onRow(const RowView& row) {
  if (offset_ns_) {
    return Action::kUnsubscribe;
  }
  const uint8_t status = status_.read(row);
  const uint16_t week = week_.read(row);
  const uint32_t ms = ms_.read(row);
  if (status < kGpsFixed3D || week == 0 || ms >= kMsPerWeek) {
    return Action::kContinue;
  }
  const int64_t offset = gpsToUnixNs(week, ms) - *row.timeNs();
  if (offset <= 0) {
    return Action::kContinue;
  }
  offset_ns_ = offset;
  return Action::kUnsubscribe;
}

}  // namespace pj_drone::ardupilot_new
