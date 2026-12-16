// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/common/gps_time.hpp"

#include <gtest/gtest.h>

using namespace pj_drone::ardupilot_new;

TEST(GpsTime, LeapSecondsFollowTheIersList) {
  EXPECT_EQ(leapSecondsAtGps(0), 0);
  EXPECT_EQ(leapSecondsAtGps(1261872000), 18);  // 2020-01-01 as GPS seconds
}

TEST(GpsTime, WeekZeroIsTheGpsEpoch) {
  EXPECT_EQ(gpsToUnixNs(0, 0), 315964800LL * 1'000'000'000);
}

TEST(GpsTime, MillisecondsOfTheWeekKeepTheirFraction) {
  EXPECT_EQ(gpsToUnixNs(0, 1500), 315964800LL * 1'000'000'000 + 1'500'000'000);
}
