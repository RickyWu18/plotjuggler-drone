// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/decode.hpp"

#include <gtest/gtest.h>

#include <deque>
#include <filesystem>

#include "bin_builder.hpp"
#include "compare_support.hpp"
#include "pj_drone_core/ardupilot_new/prescan.hpp"
#include "pj_drone_core/io/mapped_file.hpp"

using namespace pj_drone::ardupilot_new;
namespace bb = bin_builder_new;

namespace {

constexpr uint8_t kImu = 11;
constexpr uint8_t kAtt = 15;

struct Row {
  size_t topic;
  int64_t timestamp_ns;
  std::vector<SampleValue> values;
};

class RecordingSink : public TopicSink {
 public:
  size_t declareTopic(const TopicDecl& topic) override {
    topics.push_back(topic);
    schema_names.push_back(topic.schema->name);  // the schema pointer is only valid during the decode
    topics.back().schema = nullptr;
    return topics.size() - 1;
  }
  bool append(size_t topic, int64_t timestamp_ns, const SampleValue* values, size_t count) override {
    std::vector<SampleValue> row(values, values + count);
    for (SampleValue& value : row) {
      if (const auto* text = std::get_if<std::string_view>(&value)) {
        value = std::string_view(owned_text.emplace_back(*text));  // a text view is only valid inside append()
      }
    }
    rows.push_back({topic, timestamp_ns, std::move(row)});
    return rows.size() < fail_after;
  }

  std::deque<std::string> owned_text;  // a deque: growing it keeps the views into it valid
  std::vector<TopicDecl> topics;
  std::vector<std::string> schema_names;
  std::vector<Row> rows;
  size_t fail_after = static_cast<size_t>(-1);
};

void imuFormat(bb::Bytes& out) {
  bb::fmt(out, kImu, 3 + 8 + 1 + 4, "IMU", "QBf", "TimeUS,I,AccX");
}

void imuRow(bb::Bytes& out, uint64_t time_us, uint8_t instance, float acc) {
  bb::header(out, kImu);
  bb::put<uint64_t>(out, time_us);
  bb::put<uint8_t>(out, instance);
  bb::put<float>(out, acc);
}

void attFormat(bb::Bytes& out) {
  bb::fmt(out, kAtt, 3 + 8 + 2, "ATT", "Qc", "TimeUS,Roll");
}

void attRow(bb::Bytes& out, uint64_t time_us, int16_t roll) {
  bb::header(out, kAtt);
  bb::put<uint64_t>(out, time_us);
  bb::put<int16_t>(out, roll);
}

DecodeResult run(const bb::Bytes& log, RecordingSink& sink, DecodeOptions options = {}) {
  const ByteSpan span{log.data(), log.size()};
  const LogInfo info = prescan(span);
  return decode(span, info, options, sink);
}

}  // namespace

TEST(Decode, DeclaresEveryTopicBeforeTheFirstSample) {
  bb::Bytes log;
  imuFormat(log);
  attFormat(log);
  imuRow(log, 1, 0, 1.f);
  imuRow(log, 2, 1, 2.f);
  attRow(log, 3, 10);

  RecordingSink sink;
  const DecodeResult result = run(log, sink);
  EXPECT_EQ(result.status, Status::kOk);
  EXPECT_EQ(result.topics, 3u);
  EXPECT_EQ(result.series, 8u);  // IMU/0 and IMU/1 have 3 fields each, ATT has 2
  ASSERT_EQ(sink.topics.size(), 3u);
  EXPECT_EQ(sink.topics[0].name, "IMU/0");
  EXPECT_EQ(sink.topics[1].name, "IMU/1");
  EXPECT_EQ(sink.topics[2].name, "ATT");
  EXPECT_EQ(sink.topics[1].instance, 1);
  EXPECT_EQ(sink.topics[2].instance, -1);
  EXPECT_EQ(sink.schema_names[0], "IMU");
}

TEST(Decode, HashInstanceNamesTheInstanceTopics) {
  bb::Bytes log;
  imuFormat(log);
  imuRow(log, 1, 2, 1.f);
  RecordingSink sink;
  DecodeOptions options;
  options.hash_instance = true;
  run(log, sink, options);
  ASSERT_EQ(sink.topics.size(), 1u);
  EXPECT_EQ(sink.topics[0].name, "IMU/#2");
}

TEST(Decode, DeliversFieldsInTheirNativeTypeAndScaledOnesAsDouble) {
  bb::Bytes log;
  attFormat(log);
  attRow(log, 5, 150);
  RecordingSink sink;
  run(log, sink);

  ASSERT_EQ(sink.rows.size(), 1u);
  EXPECT_EQ(sink.rows[0].timestamp_ns, 5000);
  ASSERT_EQ(sink.rows[0].values.size(), 2u);
  EXPECT_EQ(std::get<uint64_t>(sink.rows[0].values[0]), 5u);
  EXPECT_DOUBLE_EQ(std::get<double>(sink.rows[0].values[1]), 1.5);
  EXPECT_EQ(sink.topics[0].fields[1].type, ValueType::kFloat64);
}

TEST(Decode, InstanceRowsGoToTheirOwnTopic) {
  bb::Bytes log;
  imuFormat(log);
  imuRow(log, 1, 0, 1.f);
  imuRow(log, 2, 1, 2.f);
  imuRow(log, 3, 0, 3.f);
  RecordingSink sink;
  run(log, sink);

  ASSERT_EQ(sink.rows.size(), 3u);
  EXPECT_EQ(sink.rows[0].topic, 0u);
  EXPECT_EQ(sink.rows[1].topic, 1u);
  EXPECT_EQ(sink.rows[2].topic, 0u);
}

TEST(Decode, UnitsAndScalesFromFmtuReachTheTopicEvenWhenTheyComeLate) {
  bb::Bytes log;
  bb::metaFormats(log);
  imuFormat(log);
  imuRow(log, 1'000'000, 0, 1.f);
  bb::unit(log, 's', "s");
  bb::mult(log, 'F', 1e-6);
  bb::fmtu(log, kImu, "s#o", "F--");
  RecordingSink sink;
  run(log, sink);

  ASSERT_EQ(sink.topics.size(), 1u);
  EXPECT_EQ(sink.topics[0].fields[0].unit, "s");
  ASSERT_EQ(sink.rows.size(), 1u);
  EXPECT_DOUBLE_EQ(std::get<double>(sink.rows[0].values[0]), 1.0);  // TimeUS scaled to seconds
}

TEST(Decode, MetaMessagesAndMessagesWithoutRowsHaveNoTopic) {
  bb::Bytes log;
  bb::metaFormats(log);
  imuFormat(log);
  attFormat(log);
  bb::unit(log, 's', "s");
  attRow(log, 1, 0);
  RecordingSink sink;
  run(log, sink);

  ASSERT_EQ(sink.topics.size(), 1u);
  EXPECT_EQ(sink.topics[0].name, "ATT");
}

TEST(Decode, GpsTimeShiftsTimestampsOnlyWhenAsked) {
  bb::Bytes log;
  bb::fmt(log, 12, 3 + 8 + 1 + 4 + 2, "GPS", "QBIH", "TimeUS,Status,GMS,GWk");
  bb::header(log, 12);
  bb::put<uint64_t>(log, 1'000'000);
  bb::put<uint8_t>(log, 3);
  bb::put<uint32_t>(log, 100'000);
  bb::put<uint16_t>(log, 2200);

  RecordingSink boot;
  run(log, boot);
  RecordingSink utc;
  DecodeOptions options;
  options.use_gps_time = true;
  run(log, utc, options);

  EXPECT_EQ(boot.rows[0].timestamp_ns, 1'000'000'000);
  EXPECT_GT(utc.rows[0].timestamp_ns, 1'000'000'000'000'000'000LL);
}

TEST(Decode, ARowWithoutATimeColumnTakesTheLastTime) {
  bb::Bytes log;
  bb::fmt(log, 20, 3 + 1, "NOTM", "B", "Value");
  attFormat(log);
  bb::header(log, 20);
  bb::put<uint8_t>(log, 1);
  attRow(log, 7, 0);
  bb::header(log, 20);
  bb::put<uint8_t>(log, 2);
  RecordingSink sink;
  run(log, sink);

  ASSERT_EQ(sink.rows.size(), 3u);
  EXPECT_EQ(sink.rows[0].timestamp_ns, 0);
  EXPECT_EQ(sink.rows[2].timestamp_ns, 7000);
}

TEST(Decode, StringFieldsAreViews) {
  bb::Bytes log;
  bb::fmt(log, 21, 3 + 8 + 4, "TXT", "Qn", "TimeUS,Name");
  bb::header(log, 21);
  bb::put<uint64_t>(log, 1);
  bb::putStr(log, "abcd", 4);
  RecordingSink sink;
  run(log, sink);
  ASSERT_EQ(sink.rows.size(), 1u);
  EXPECT_EQ(std::get<std::string_view>(sink.rows[0].values[1]), "abcd");
  EXPECT_EQ(sink.topics[0].fields[1].type, ValueType::kString);
}

TEST(Decode, SinkCanAbort) {
  bb::Bytes log;
  attFormat(log);
  for (uint64_t i = 0; i < 10; i++) {
    attRow(log, i, 0);
  }
  RecordingSink sink;
  sink.fail_after = 3;
  const DecodeResult result = run(log, sink);
  EXPECT_EQ(result.status, Status::kSinkError);
  EXPECT_EQ(sink.rows.size(), 3u);
}

TEST(Decode, ProgressCanCancelAndKeepsWhatWasDelivered) {
  bb::Bytes log;
  attFormat(log);
  for (uint64_t i = 0; i < 1000; i++) {
    attRow(log, i, 0);
  }
  size_t calls = 0;
  DecodeOptions options;
  options.progress = [&](size_t, size_t) { return ++calls < 3; };
  RecordingSink sink;
  const DecodeResult result = run(log, sink, options);
  EXPECT_EQ(result.status, Status::kCancelled);
  EXPECT_GT(sink.rows.size(), 0u);
  EXPECT_LT(sink.rows.size(), 1000u);
}

// ---- MODE names and descriptions ----

namespace {

constexpr uint8_t kVer = 13;
constexpr uint8_t kMode = 30;

// A log of the given vehicle (VER.BU) with one MODE row.
bb::Bytes modeLog(uint8_t build_id, uint8_t mode) {
  bb::Bytes log;
  bb::fmt(log, kVer, 3 + 8 + 1 + 64, "VER", "QBZ", "TimeUS,BU,FWS");
  bb::fmt(log, kMode, 3 + 8 + 1 + 1, "MODE", "QBB", "TimeUS,Mode,Rsn");
  bb::header(log, kMode);
  bb::put<uint64_t>(log, 1);
  bb::put<uint8_t>(log, mode);
  bb::put<uint8_t>(log, 0);
  // The vehicle is only named after the MODE row: the name must not depend on the order.
  bb::header(log, kVer);
  bb::put<uint64_t>(log, 2);
  bb::put<uint8_t>(log, build_id);
  bb::putStr(log, "", 64);
  return log;
}

// The row of the MODE topic (the other topic of modeLog() is VER).
const Row& modeRow(const RecordingSink& sink) {
  for (const Row& row : sink.rows) {
    if (sink.topics[row.topic].name == "MODE") {
      return row;
    }
  }
  return sink.rows.front();
}

}  // namespace

TEST(Decode, ModeRowsAreNamedForTheVehicleEvenWhenItIsKnownLast) {
  RecordingSink sink;
  run(modeLog(2, 3), sink);  // Copter, mode 3
  ASSERT_EQ(sink.rows.size(), 2u);
  const Row& row = modeRow(sink);
  ASSERT_EQ(row.values.size(), 4u);  // TimeUS, Mode, Rsn and the derived ModeName
  EXPECT_EQ(std::get<std::string_view>(row.values[3]), "AUTO");
  EXPECT_EQ(sink.topics[1].fields.back().name, "ModeName");
  EXPECT_EQ(sink.topics[1].fields.back().type, ValueType::kString);
}

TEST(Decode, AModeTheTableLacksIsUnknown) {
  RecordingSink sink;
  run(modeLog(2, 200), sink);
  EXPECT_EQ(std::get<std::string_view>(modeRow(sink).values[3]), "Unknown(200)");
}

TEST(Decode, AUserModeTableReplacesTheBuiltInOne) {
  ModeOverride entry;
  entry.vehicle = VehicleType::kCopter;
  entry.modes = {{3, "MY AUTO"}};
  DecodeOptions options;
  options.mode_overrides = {entry};
  RecordingSink sink;
  run(modeLog(2, 3), sink, options);
  EXPECT_EQ(std::get<std::string_view>(modeRow(sink).values[3]), "MY AUTO");
}

TEST(Decode, TopicsAreDescribedByTheMetadataOfTheVehicle) {
  LogMetadata metadata;
  metadata.messages["ATT"].description = "Attitude";
  metadata.messages["ATT"].fields["Roll"] = {"roll angle", "deg"};
  metadata.messages["ATT"].fields["TimeUS"] = {"time", "us"};
  bb::Bytes log;
  bb::metaFormats(log);
  attFormat(log);
  bb::unit(log, 's', "s");
  bb::fmtu(log, kAtt, "s-", "F-");
  attRow(log, 1, 0);

  DecodeOptions options;
  options.log_metadata = &metadata;
  RecordingSink sink;
  run(log, sink, options);

  ASSERT_EQ(sink.topics.size(), 1u);
  EXPECT_EQ(sink.topics[0].description, "Attitude");
  EXPECT_EQ(sink.topics[0].fields[1].description, "roll angle");
  EXPECT_EQ(sink.topics[0].fields[1].unit, "deg");  // the log gives none: the metadata's unit
  EXPECT_EQ(sink.topics[0].fields[0].unit, "s");    // the log's unit wins over the metadata's
}

TEST(Decode, AMessageTheMetadataDoesNotKnowHasNoDescription) {
  LogMetadata metadata;
  metadata.messages["IMU"].description = "Inertial";
  bb::Bytes log;
  attFormat(log);
  attRow(log, 1, 0);
  DecodeOptions options;
  options.log_metadata = &metadata;
  RecordingSink sink;
  run(log, sink, options);
  EXPECT_EQ(sink.topics[0].description, "");
  EXPECT_EQ(sink.topics[0].fields[1].description, "");
}

// ---- Against the old parser, on a real log ----

namespace {

std::filesystem::path repoFile(const char* name) {
  return std::filesystem::path(PJ_REPO_ROOT) / name;
}

}  // namespace

class DecodeMatchesOldParser : public testing::TestWithParam<std::pair<bool, bool>> {};

TEST_P(DecodeMatchesOldParser, OnTheArduPilotTestLog) {
  const std::filesystem::path path = repoFile("output.BIN");
  pj_drone::io::MappedFile file;
  if (!std::filesystem::exists(path) || !file.open(path)) {
    GTEST_SKIP() << path.string() << " is not there";
  }
  const auto [hash_instance, gps_time] = GetParam();
  const auto old_digests = compare_support::digestOld(file.data(), file.size(), hash_instance, gps_time);
  const auto new_digests = compare_support::digestNew(file.data(), file.size(), hash_instance, gps_time);
  ASSERT_FALSE(old_digests.empty());
  EXPECT_EQ(compare_support::describeDifferences(old_digests, new_digests), "");
}

INSTANTIATE_TEST_SUITE_P(
    Options, DecodeMatchesOldParser,
    testing::Values(std::pair{false, false}, std::pair{true, false}, std::pair{false, true}));
