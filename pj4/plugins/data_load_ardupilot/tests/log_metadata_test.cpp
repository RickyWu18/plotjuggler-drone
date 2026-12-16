// SPDX-License-Identifier: MIT

#include "../log_metadata.hpp"

#include <gtest/gtest.h>

namespace {

namespace ap = pj_drone::ardupilot_new;
using ardupilot_detail::parseLogMetadata;

constexpr const char* kJson = R"({
  "firmware": {"git_sha": "abc123", "git_branch": "master"},
  "logformats": [
    {"name": "ATT", "description": "Canonical  vehicle\n attitude",
     "fields": [{"name": "Roll", "units": "deg", "description": "achieved vehicle roll"}, {"name": "Pitch"}]},
    {"name": "BARO"}
  ]})";

constexpr const char* kXml = R"(<?xml version="1.0" encoding="utf-8"?>
<loggermessagefile>
  <firmware git_sha="abc123" git_branch="master"/>
  <logformat name="ATT">
    <description>Canonical  vehicle
      attitude</description>
    <fields>
      <field name="Roll" units="deg" type="float"><description>achieved vehicle roll</description></field>
      <field name="Pitch"/>
    </fields>
  </logformat>
  <logformat name="BARO"/>
</loggermessagefile>)";

void expectSample(const ap::LogMetadata& metadata) {
  EXPECT_EQ(metadata.git_sha, "abc123");
  ASSERT_EQ(metadata.messages.size(), 2U);
  const auto& att = metadata.messages.at("ATT");
  EXPECT_EQ(att.description, "Canonical vehicle attitude");
  ASSERT_EQ(att.fields.size(), 2U);
  EXPECT_EQ(att.fields.at("Roll").description, "achieved vehicle roll");
  EXPECT_EQ(att.fields.at("Roll").unit, "deg");
  EXPECT_EQ(att.fields.at("Pitch").description, "");
  EXPECT_EQ(att.fields.at("Pitch").unit, "");
  EXPECT_TRUE(metadata.messages.at("BARO").fields.empty());
}

TEST(LogMetadata, ParsesJson) {
  const auto result = parseLogMetadata(kJson);
  ASSERT_EQ(result.error, "");
  expectSample(result.metadata);
}

TEST(LogMetadata, ParsesXml) {
  const auto result = parseLogMetadata(kXml);
  ASSERT_EQ(result.error, "");
  expectSample(result.metadata);
}

TEST(LogMetadata, XmlAfterBomAndWhitespaceIsStillXml) {
  const auto result = parseLogMetadata(std::string("\xEF\xBB\xBF \n") + kXml);
  EXPECT_EQ(result.error, "");
}

TEST(LogMetadata, GitShaIsOptional) {
  const auto result = parseLogMetadata(R"({"logformats": [{"name": "ATT"}]})");
  ASSERT_EQ(result.error, "");
  EXPECT_EQ(result.metadata.git_sha, "");
}

TEST(LogMetadata, RejectsBadDocuments) {
  EXPECT_NE(parseLogMetadata("").error, "");
  EXPECT_NE(parseLogMetadata("not json").error, "");
  EXPECT_NE(parseLogMetadata("[]").error, "");
  EXPECT_NE(parseLogMetadata("{}").error, "");
  EXPECT_NE(parseLogMetadata(R"({"logformats": []})").error, "");
  EXPECT_NE(parseLogMetadata(R"({"logformats": [{"description": "no name"}]})").error, "");
  EXPECT_NE(parseLogMetadata(R"({"logformats": [{"name": "ATT", "fields": [{"description": "no name"}]}]})").error, "");
  EXPECT_NE(parseLogMetadata("<other/>").error, "");
  EXPECT_NE(parseLogMetadata("<loggermessagefile/>").error, "");
  EXPECT_NE(parseLogMetadata("<loggermessagefile><logformat/></loggermessagefile>").error, "");
  EXPECT_NE(parseLogMetadata("<loggermessagefile><logformat").error, "");
}

}  // namespace
