// SPDX-License-Identifier: MIT

#include "../ardupilot_log.hpp"

#include <gtest/gtest.h>

#include <pj_base/builtin/log_codec.hpp>

namespace {

using ardupilot_detail::logLevelOf;
using ardupilot_detail::toLog;
using Level = PJ::sdk::Log::Level;

TEST(ArdupilotLog, SeverityMapsToLevel) {
  EXPECT_EQ(logLevelOf(-1), Level::kInfo);
  EXPECT_EQ(logLevelOf(0), Level::kFatal);
  EXPECT_EQ(logLevelOf(2), Level::kFatal);
  EXPECT_EQ(logLevelOf(3), Level::kError);
  EXPECT_EQ(logLevelOf(4), Level::kWarning);
  EXPECT_EQ(logLevelOf(5), Level::kInfo);
  EXPECT_EQ(logLevelOf(6), Level::kInfo);
  EXPECT_EQ(logLevelOf(7), Level::kDebug);
  EXPECT_EQ(logLevelOf(8), Level::kInfo);
}

TEST(ArdupilotLog, MessageBecomesLogWithEmptySource) {
  const auto info = toLog({1000, "PreArm: Compass", -1});
  EXPECT_EQ(info.timestamp_ns, 1000);
  EXPECT_EQ(info.message, "PreArm: Compass");
  EXPECT_EQ(info.level, Level::kInfo);

  const auto error = toLog({2000, "Battery failsafe", 3});
  EXPECT_EQ(error.level, Level::kError);
  EXPECT_TRUE(error.category.empty());
  EXPECT_TRUE(error.source.empty());
}

TEST(ArdupilotLog, LogSurvivesTheCodec) {
  const auto log = toLog({1000, "Battery failsafe", 3});
  const auto bytes = PJ::serializeLog(log);
  const auto decoded = PJ::deserializeLog(bytes.data(), bytes.size());

  ASSERT_TRUE(decoded);
  EXPECT_EQ(*decoded, log);
}

}  // namespace
