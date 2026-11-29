// SPDX-License-Identifier: MIT

#include "../ardupilot_log.hpp"

#include <gtest/gtest.h>

#include <pj_base/builtin/log_codec.hpp>

namespace {

using ardupilot_detail::buildLogs;
using ardupilot_detail::logLevelOf;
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

TEST(ArdupilotLog, OneLogPerMessageWithEmptySource) {
  const auto logs = buildLogs({{1000, "PreArm: Compass", -1}, {2000, "Battery failsafe", 3}});

  ASSERT_EQ(logs.size(), 2u);
  EXPECT_EQ(logs[0].timestamp_ns, 1000);
  EXPECT_EQ(logs[0].message, "PreArm: Compass");
  EXPECT_EQ(logs[0].level, Level::kInfo);
  EXPECT_EQ(logs[1].level, Level::kError);
  EXPECT_TRUE(logs[1].category.empty());
  EXPECT_TRUE(logs[1].source.empty());
}

TEST(ArdupilotLog, LogSurvivesTheCodec) {
  const auto logs = buildLogs({{1000, "Battery failsafe", 3}});
  const auto bytes = PJ::serializeLog(logs[0]);
  const auto decoded = PJ::deserializeLog(bytes.data(), bytes.size());

  ASSERT_TRUE(decoded);
  EXPECT_EQ(*decoded, logs[0]);
}

TEST(ArdupilotLog, EmptyInputGivesNoLogs) {
  EXPECT_TRUE(buildLogs({}).empty());
}

}  // namespace
