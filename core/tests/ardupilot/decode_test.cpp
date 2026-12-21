// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot/decode.hpp"

#include <gtest/gtest.h>

#include <deque>
#include <string>
#include <vector>

#include "bin_builder.hpp"
#include "pj_drone_core/ardupilot/prescan.hpp"

using namespace pj_drone::ardupilot;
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
    rows_before_topic.push_back(rows.size());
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
  bool finish() override {
    rows_at_finish.push_back(rows.size());
    return finish_result;
  }

  std::deque<std::string> owned_text;  // a deque: growing it keeps the views into it valid
  std::vector<TopicDecl> topics;
  std::vector<size_t> rows_before_topic;  // by topic: the rows appended when it was declared
  std::vector<Row> rows;
  std::vector<size_t> rows_at_finish;  // rows.size() at each finish() call
  size_t fail_after = static_cast<size_t>(-1);
  bool finish_result = true;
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

// By reference: DecodeResult::mode_table may point into the caller's options.
DecodeResult run(const bb::Bytes& log, RecordingSink& sink, const DecodeOptions& options = {}) {
  const ByteSpan span{log.data(), log.size()};
  const PrescanResult info = prescan(span);
  return decode(span, info, options, sink);
}

}  // namespace

TEST(Decode, DeclaresEachTopicAtItsFirstRow) {
  bb::Bytes log;
  imuFormat(log);
  attFormat(log);
  attRow(log, 1, 10);
  imuRow(log, 2, 1, 2.f);
  imuRow(log, 3, 0, 1.f);
  imuRow(log, 4, 1, 2.f);

  RecordingSink sink;
  const DecodeResult result = run(log, sink);
  EXPECT_EQ(result.status, Status::kOk);
  EXPECT_EQ(result.topics, 3u);
  EXPECT_EQ(result.series, 8u);  // IMU/0 and IMU/1 have 3 fields each, ATT has 2
  ASSERT_EQ(sink.topics.size(), 3u);
  EXPECT_EQ(sink.topics[0].name, "ATT");
  EXPECT_EQ(sink.topics[1].name, "IMU/1");
  EXPECT_EQ(sink.topics[2].name, "IMU/0");
  EXPECT_EQ(sink.topics[1].instance, 1);
  EXPECT_EQ(sink.topics[0].instance, -1);
  EXPECT_EQ(sink.rows_before_topic, (std::vector<size_t>{0, 1, 2}));  // right before its first row
}

TEST(Decode, InstancesAreSplitByAnFmtuThatComesAfterTheData) {
  bb::Bytes log;
  bb::metaFormats(log);
  bb::fmt(log, 20, 3 + 8 + 1 + 4, "BARO", "QBf", "TimeUS,Sensor,Press");
  const auto baro = [&](uint64_t time_us, uint8_t sensor) {
    bb::header(log, 20);
    bb::put<uint64_t>(log, time_us);
    bb::put<uint8_t>(log, sensor);
    bb::put<float>(log, 1.f);
  };
  baro(1, 0);
  baro(2, 1);
  bb::fmtu(log, 20, "s#P", "F--");  // only the unit "#" names the instance column, and it comes last
  RecordingSink sink;
  run(log, sink);

  ASSERT_EQ(sink.topics.size(), 2u);
  EXPECT_EQ(sink.topics[0].name, "BARO/0");
  EXPECT_EQ(sink.topics[1].name, "BARO/1");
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
  const DecodeResult on_boot = run(log, boot);
  RecordingSink utc;
  DecodeOptions options;
  options.use_gps_time = true;
  const DecodeResult on_utc = run(log, utc, options);

  EXPECT_EQ(boot.rows[0].timestamp_ns, 1'000'000'000);
  EXPECT_GT(utc.rows[0].timestamp_ns, 1'000'000'000'000'000'000LL);
  // The result reports the offset the samples got, so a host puts its collectors' rows on the same clock.
  EXPECT_EQ(on_boot.time_offset_ns, 0);
  EXPECT_EQ(on_utc.time_offset_ns, utc.rows[0].timestamp_ns - boot.rows[0].timestamp_ns);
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

TEST(Decode, ARowWithoutATimeColumnTakesTheTimeOfTheLastDataRowNotOfAMetaRow) {
  bb::Bytes log;
  bb::metaFormats(log);
  bb::fmt(log, 20, 3 + 1, "NOTM", "B", "Value");
  attFormat(log);
  attRow(log, 7, 0);
  bb::unit(log, 'm', "m");  // a UNIT row has a TimeUS of its own (0 here)
  bb::header(log, 20);
  bb::put<uint8_t>(log, 1);
  RecordingSink sink;
  run(log, sink);

  ASSERT_EQ(sink.rows.size(), 2u);
  EXPECT_EQ(sink.rows[1].timestamp_ns, 7000);
}

TEST(Decode, TheLastTimeIsThatOfTheLastDeliveredRowWithOne) {
  bb::Bytes log;
  bb::metaFormats(log);
  imuFormat(log);
  attFormat(log);
  imuRow(log, 5000, 0, 1.f);
  attRow(log, 9000, 0);
  imuRow(log, 7000, 0, 1.f);  // log order, not the largest time
  bb::unit(log, 's', "s");    // a meta row (TimeUS 0) is not delivered: it does not move it
  RecordingSink sink;
  EXPECT_EQ(run(log, sink).last_boot_ns, 7'000'000);

  RecordingSink empty_sink;
  EXPECT_FALSE(run({}, empty_sink).last_boot_ns.has_value());
}

TEST(Decode, ARedefinedIdIsFramedByItsFirstDefinitionAsInThePrescan) {
  bb::Bytes log;
  attFormat(log);
  attRow(log, 1, 10);
  bb::fmt(log, kAtt, 3 + 8 + 4, "ATT2", "Qi", "TimeUS,Other");  // same id, another length: ignored
  attRow(log, 2, 20);
  const ByteSpan span{log.data(), log.size()};
  const PrescanResult info = prescan(span);
  RecordingSink sink;
  decode(span, info, {}, sink);

  EXPECT_EQ(info.fmt_conflicts, 1u);
  ASSERT_EQ(sink.topics.size(), 1u);
  EXPECT_EQ(sink.topics[0].name, "ATT");
  ASSERT_EQ(sink.rows.size(), 2u);
  EXPECT_EQ(sink.rows[1].timestamp_ns, 2000);
  EXPECT_DOUBLE_EQ(std::get<double>(sink.rows[1].values[1]), 0.2);
}

TEST(Decode, ADefinitionLongerThanItsPacketGivesNoTopic) {
  bb::Bytes log;
  bb::fmt(log, 22, 3 + 4, "BAD", "QB", "TimeUS,V");  // the fields need 9 bytes, the packet holds 4
  bb::header(log, 22);
  bb::put<uint32_t>(log, 0);
  attFormat(log);
  attRow(log, 1, 0);
  RecordingSink sink;
  run(log, sink);

  ASSERT_EQ(sink.topics.size(), 1u);
  EXPECT_EQ(sink.topics[0].name, "ATT");
  EXPECT_EQ(sink.rows.size(), 1u);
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
  EXPECT_EQ(result.status, Status::kFailed);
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

TEST(Decode, TheSinkIsFinishedOnceAfterTheLastRow) {
  bb::Bytes log;
  attFormat(log);
  for (uint64_t i = 0; i < 10; i++) {
    attRow(log, i, 0);
  }
  RecordingSink sink;
  const DecodeResult result = run(log, sink);
  EXPECT_EQ(result.status, Status::kOk);
  EXPECT_EQ(sink.rows_at_finish, (std::vector<size_t>{10}));
}

TEST(Decode, TheSinkIsFinishedAfterACancelOrAFailure) {
  bb::Bytes log;
  attFormat(log);
  for (uint64_t i = 0; i < 1000; i++) {
    attRow(log, i, 0);
  }
  DecodeOptions options;
  size_t calls = 0;
  options.progress = [&](size_t, size_t) { return ++calls < 3; };
  RecordingSink cancelled;
  EXPECT_EQ(run(log, cancelled, options).status, Status::kCancelled);
  EXPECT_EQ(cancelled.rows_at_finish, (std::vector<size_t>{cancelled.rows.size()}));

  RecordingSink refusing;
  refusing.fail_after = 3;
  EXPECT_EQ(run(log, refusing).status, Status::kFailed);
  EXPECT_EQ(refusing.rows_at_finish, (std::vector<size_t>{3}));
}

TEST(Decode, ASinkThatCannotFinishFailsTheDecode) {
  bb::Bytes log;
  attFormat(log);
  attRow(log, 1, 0);
  RecordingSink sink;
  sink.finish_result = false;
  EXPECT_EQ(run(log, sink).status, Status::kFailed);
}

// ---- MODE names and descriptions ----

namespace {

constexpr uint8_t kVer = 13;
constexpr uint8_t kMode = 30;

bb::Bytes modeLog(uint8_t build_id, uint8_t mode) {
  bb::Bytes log;
  bb::fmt(log, kVer, 3 + 8 + 1 + 64, "VER", "QBZ", "TimeUS,BU,FWS");
  bb::fmt(log, kMode, 3 + 8 + 1 + 1, "MODE", "QBB", "TimeUS,Mode,Rsn");
  bb::header(log, kMode);
  bb::put<uint64_t>(log, 1);
  bb::put<uint8_t>(log, mode);
  bb::put<uint8_t>(log, 0);
  // VER after MODE: naming must not depend on row order.
  bb::header(log, kVer);
  bb::put<uint64_t>(log, 2);
  bb::put<uint8_t>(log, build_id);
  bb::putStr(log, "", 64);
  return log;
}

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
  const TopicDecl& mode = sink.topics[row.topic];
  EXPECT_EQ(mode.fields.back().name, "ModeName");
  EXPECT_EQ(mode.fields.back().type, ValueType::kString);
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
  const DecodeResult result = run(modeLog(2, 3), sink, options);
  EXPECT_EQ(std::get<std::string_view>(modeRow(sink).values[3]), "MY AUTO");
  EXPECT_EQ(result.mode_table, &options.mode_overrides[0]);
}

// The table the result reports is the one that named the ModeName column, so a ModeCollector given it names the same.
TEST(Decode, ReportsTheModeTableThatNamedTheRows) {
  const bb::Bytes log = modeLog(2, 3);  // Copter, mode 3
  const ByteSpan span{log.data(), log.size()};
  const PrescanResult info = prescan(span);
  RecordingSink sink;
  ModeCollector modes;
  const DecodeResult result = decode(span, info, {}, sink, {&modes});

  ASSERT_NE(result.mode_table, nullptr);
  EXPECT_EQ(result.mode_table, resolveModeOverride({}, info.vehicle));  // the built-in Copter table
  const std::vector<ModeChange> changes = modes.take(result.time_offset_ns, result.mode_table);
  ASSERT_EQ(changes.size(), 1u);
  EXPECT_EQ(changes[0].name, std::get<std::string_view>(modeRow(sink).values[3]));
}

TEST(Decode, AVehicleWithoutAModeTableReportsNone) {
  RecordingSink sink;
  EXPECT_EQ(run(modeLog(12, 3), sink).mode_table, nullptr);  // Blimp has no mode enum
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

// ---- Framing ----

TEST(Decode, MessageIdZeroIsAnOrdinaryMessage) {
  bb::Bytes log;
  bb::fmt(log, 0, 3 + 8 + 4 + 4, "CTUN", "Qff", "TimeUS,A,B");
  bb::header(log, 0);
  bb::put<uint64_t>(log, 7);
  bb::put<float>(log, 1.f);
  bb::put<float>(log, 2.f);
  RecordingSink sink;
  run(log, sink);
  ASSERT_EQ(sink.rows.size(), 1u);
  EXPECT_EQ(sink.topics[sink.rows[0].topic].name, "CTUN");
}

TEST(Decode, APacketLongerThanTheRestOfTheLogIsSteppedOverAndTheRowsAfterItStillCome) {
  constexpr uint8_t kBig = 171;
  bb::Bytes log;
  bb::fmt(log, kBig, 255, "BIG", "Q", "TimeUS");
  attFormat(log);
  attRow(log, 1, 0);
  bb::header(log, kBig);  // claims 252 payload bytes; far fewer remain
  attRow(log, 2, 0);
  RecordingSink sink;
  run(log, sink);
  ASSERT_EQ(sink.rows.size(), 2u);
  EXPECT_EQ(sink.rows[1].timestamp_ns, 2000);
}

// ---- MODE names from the firmware string ----

namespace {

constexpr uint8_t kMsg = 31;

void modeFormats(bb::Bytes& log) {
  bb::fmt(log, kVer, 3 + 8 + 1 + 64, "VER", "QBZ", "TimeUS,BU,FWS");
  bb::fmt(log, kMode, 3 + 8 + 1 + 1, "MODE", "QBB", "TimeUS,Mode,Rsn");
  bb::fmt(log, kMsg, 3 + 8 + 64, "MSG", "QZ", "TimeUS,Message");
}

void verRow(bb::Bytes& log, uint8_t build_id, const std::string& firmware) {
  bb::header(log, kVer);
  bb::put<uint64_t>(log, 1);
  bb::put<uint8_t>(log, build_id);
  bb::putStr(log, firmware, 64);
}

void modeRowOf(bb::Bytes& log, uint8_t mode) {
  bb::header(log, kMode);
  bb::put<uint64_t>(log, 1);
  bb::put<uint8_t>(log, mode);
  bb::put<uint8_t>(log, 0);
}

void msgRow(bb::Bytes& log, const std::string& text) {
  bb::header(log, kMsg);
  bb::put<uint64_t>(log, 1);
  bb::putStr(log, text, 64);
}

std::vector<std::string> modeNames(const RecordingSink& sink) {
  std::vector<std::string> names;
  for (const Row& row : sink.rows) {
    if (sink.topics[row.topic].name == "MODE") {
      names.emplace_back(std::get<std::string_view>(row.values.back()));
    }
  }
  return names;
}

}  // namespace

TEST(Decode, AVehicleKnownOnlyFromTheFirmwareBannerNamesTheModes) {
  bb::Bytes log;
  modeFormats(log);
  msgRow(log, "ArduPlane V4.5.0 (abc)");
  modeRowOf(log, 5);
  RecordingSink sink;
  run(log, sink);
  EXPECT_EQ(modeNames(sink), std::vector<std::string>{"FBWA"});  // Plane's mode 5, not Copter's LOITER
}

TEST(Decode, VehicleSourcesInConflictLeaveTheModesUnnamed) {
  bb::Bytes log;
  modeFormats(log);
  verRow(log, 3, "ArduCopter V4.5.0");  // BU says Plane, FWS says Copter: neither is picked
  modeRowOf(log, 5);
  RecordingSink sink;
  const DecodeResult result = run(log, sink);
  EXPECT_EQ(result.mode_table, nullptr);
  EXPECT_EQ(modeNames(sink), std::vector<std::string>{"Unknown(5)"});
}

TEST(Decode, AUserEntryMatchingTheFirmwareNamesTheModesDespiteAConflict) {
  bb::Bytes log;
  modeFormats(log);
  verRow(log, 3, "ArduCopter V4.5.0");
  modeRowOf(log, 5);
  ModeOverride entry;
  entry.match = "ArduCopter";
  entry.modes = {{5, "LOITER"}};
  DecodeOptions options;
  options.mode_overrides = {entry};
  RecordingSink sink;
  run(log, sink, options);
  EXPECT_EQ(modeNames(sink), std::vector<std::string>{"LOITER"});
}

TEST(Decode, AUserEntryMatchingTheFirmwareAlsoNamesTheModesBeforeIt) {
  bb::Bytes log;
  modeFormats(log);
  modeRowOf(log, 30);
  verRow(log, 2, "MyBuild [ArduCopter V4.5.0]");
  modeRowOf(log, 30);
  ModeOverride entry;
  entry.match = "MyBuild";
  entry.modes = {{30, "FOO"}};
  DecodeOptions options;
  options.mode_overrides = {entry};
  RecordingSink sink;
  run(log, sink, options);
  EXPECT_EQ(modeNames(sink), (std::vector<std::string>{"FOO", "FOO"}));
}

TEST(Decode, ModeRowsDeliveredBeforeACancelAreNamed) {
  bb::Bytes log;
  modeFormats(log);
  verRow(log, 2, "ArduCopter V4.5.0");
  modeRowOf(log, 5);
  for (int i = 0; i < 50; i++) {
    msgRow(log, "padding");
  }
  DecodeOptions options;
  options.progress = [](size_t pos, size_t total) { return pos * 2 < total; };  // cancel halfway
  RecordingSink sink;
  const DecodeResult result = run(log, sink, options);
  EXPECT_EQ(result.status, Status::kCancelled);
  EXPECT_EQ(modeNames(sink), std::vector<std::string>{"LOITER"});
}
