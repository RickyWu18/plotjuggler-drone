// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>

#include <optional>

#include "bin_builder.hpp"
#include "pj_drone_core/ardupilot/collectors/arm_collector.hpp"
#include "pj_drone_core/ardupilot/collectors/file_collector.hpp"
#include "pj_drone_core/ardupilot/collectors/gps_offset_collector.hpp"
#include "pj_drone_core/ardupilot/collectors/message_collector.hpp"
#include "pj_drone_core/ardupilot/collectors/mode_collector.hpp"
#include "pj_drone_core/ardupilot/collectors/parameter_collector.hpp"
#include "pj_drone_core/ardupilot/collectors/vehicle_collector.hpp"
#include "pj_drone_core/ardupilot/decode.hpp"
#include "pj_drone_core/ardupilot/prescan.hpp"
#include "pj_drone_core/ardupilot/tools/embedded_file_tools.hpp"
#include "pj_drone_core/ardupilot/walk/field_binding.hpp"
#include "pj_drone_core/ardupilot/walk/walk.hpp"

using namespace pj_drone::ardupilot;
namespace bb = bin_builder_new;

namespace {

constexpr uint8_t kParm = 40;
constexpr uint8_t kMsg = 41;
constexpr uint8_t kArm = 42;
constexpr uint8_t kMode = 43;
constexpr uint8_t kFile = 44;
constexpr uint8_t kVer = 45;
constexpr uint8_t kAtt = 46;
constexpr uint8_t kGps = 47;

void defineAll(bb::Bytes& log) {
  bb::fmt(log, kParm, 3 + 8 + 16 + 4, "PARM", "QNf", "TimeUS,Name,Value");
  bb::fmt(log, kMsg, 3 + 8 + 64, "MSG", "QZ", "TimeUS,Message");
  bb::fmt(log, kArm, 3 + 8 + 1 + 4 + 1 + 1, "ARM", "QBIBB", "TimeUS,ArmState,ArmChecks,Forced,Method");
  bb::fmt(log, kMode, 3 + 8 + 1 + 1, "MODE", "QBB", "TimeUS,Mode,Rsn");
  bb::fmt(log, kFile, 3 + 8 + 16 + 4 + 1 + 64, "FILE", "QNIBZ", "TimeUS,FileName,Offset,Length,Data");
  bb::fmt(log, kVer, 3 + 8 + 1 + 64, "VER", "QBZ", "TimeUS,BU,FWS");
  bb::fmt(log, kAtt, 3 + 8 + 2, "ATT", "Qc", "TimeUS,Roll");
  bb::fmt(log, kGps, 3 + 8 + 1 + 4 + 2, "GPS", "QBIH", "TimeUS,Status,GMS,GWk");
}

void parm(bb::Bytes& log, uint64_t time_us, const std::string& name, float value) {
  bb::header(log, kParm);
  bb::put<uint64_t>(log, time_us);
  bb::putStr(log, name, 16);
  bb::put<float>(log, value);
}

void msg(bb::Bytes& log, uint64_t time_us, const std::string& text) {
  bb::header(log, kMsg);
  bb::put<uint64_t>(log, time_us);
  bb::putStr(log, text, 64);
}

void arm(bb::Bytes& log, uint64_t time_us, uint8_t state, uint32_t checks, uint8_t forced, uint8_t method) {
  bb::header(log, kArm);
  bb::put<uint64_t>(log, time_us);
  bb::put<uint8_t>(log, state);
  bb::put<uint32_t>(log, checks);
  bb::put<uint8_t>(log, forced);
  bb::put<uint8_t>(log, method);
}

void mode(bb::Bytes& log, uint64_t time_us, uint8_t number, uint8_t reason) {
  bb::header(log, kMode);
  bb::put<uint64_t>(log, time_us);
  bb::put<uint8_t>(log, number);
  bb::put<uint8_t>(log, reason);
}

void ver(bb::Bytes& log, uint64_t time_us, uint8_t build_id) {
  bb::header(log, kVer);
  bb::put<uint64_t>(log, time_us);
  bb::put<uint8_t>(log, build_id);
  bb::putStr(log, "", 64);
}

void file(bb::Bytes& log, const std::string& name, uint32_t offset, const std::string& data) {
  bb::header(log, kFile);
  bb::put<uint64_t>(log, 1);
  bb::putStr(log, name, 16);
  bb::put<uint32_t>(log, offset);
  bb::put<uint8_t>(log, static_cast<uint8_t>(data.size()));
  bb::putStr(log, data, 64);
}

void gps(bb::Bytes& log, uint64_t time_us, uint8_t status, uint32_t ms_of_week, uint16_t week) {
  bb::header(log, kGps);
  bb::put<uint64_t>(log, time_us);
  bb::put<uint8_t>(log, status);
  bb::put<uint32_t>(log, ms_of_week);
  bb::put<uint16_t>(log, week);
}

std::optional<int64_t> gpsOffsetAt(uint32_t ms_of_week, uint16_t week) {
  bb::Bytes log;
  defineAll(log);
  gps(log, 1'000'000, 3, ms_of_week, week);
  GpsOffsetCollector collector;
  walk({log.data(), log.size()}, {&collector});
  return collector.offset();
}

void att(bb::Bytes& log, uint64_t time_us, int16_t roll) {
  bb::header(log, kAtt);
  bb::put<uint64_t>(log, time_us);
  bb::put<int16_t>(log, roll);
}

WalkResult walkLog(const bb::Bytes& log, const std::vector<Collector*>& collectors) {
  return walk({log.data(), log.size()}, collectors);
}

}  // namespace

TEST(Collectors, ParametersKeepTheLastValueInTheOrderOfFirstAppearance) {
  bb::Bytes log;
  defineAll(log);
  parm(log, 1, "B_PARAM", 1.f);
  parm(log, 2, "A_PARAM", 2.f);
  parm(log, 3, "B_PARAM", 3.f);
  ParameterCollector collector;
  walkLog(log, {&collector});
  const std::vector<Parameter> parameters = collector.take();
  ASSERT_EQ(parameters.size(), 2u);
  EXPECT_EQ(parameters[0].name, "B_PARAM");
  EXPECT_DOUBLE_EQ(parameters[0].value, 3.0);
  EXPECT_EQ(parameters[1].name, "A_PARAM");
}

TEST(Collectors, ParametersReadAValueThatIsNotAFloat) {
  bb::Bytes log;
  bb::fmt(log, kParm, 3 + 8 + 16 + 8, "PARM", "QNd", "TimeUS,Name,Value");
  bb::header(log, kParm);
  bb::put<uint64_t>(log, 1);
  bb::putStr(log, "A_PARAM", 16);
  bb::put<double>(log, 2.5);
  ParameterCollector collector;
  walkLog(log, {&collector});
  const std::vector<Parameter> parameters = collector.take();
  ASSERT_EQ(parameters.size(), 1u);
  EXPECT_DOUBLE_EQ(parameters[0].value, 2.5);
}

TEST(Collectors, ParametersWithoutAValueAreNotCollected) {
  bb::Bytes log;
  bb::fmt(log, kParm, 3 + 8 + 16, "PARM", "QN", "TimeUS,Name");
  bb::header(log, kParm);
  bb::put<uint64_t>(log, 1);
  bb::putStr(log, "A_PARAM", 16);
  ParameterCollector collector;
  walkLog(log, {&collector});
  EXPECT_TRUE(collector.take().empty());
}

TEST(Collectors, MessagesSkipEmptyTextAndKeepTheirTime) {
  bb::Bytes log;
  defineAll(log);
  msg(log, 1'000'000, "Init");
  msg(log, 2'000'000, "");
  msg(log, 3'000'000, "Armed");
  MessageCollector collector;
  walkLog(log, {&collector});
  const std::vector<LogMessage> messages = collector.take();
  ASSERT_EQ(messages.size(), 2u);
  EXPECT_EQ(messages[0].message, "Init");
  EXPECT_EQ(messages[0].timestamp_ns, 1'000'000'000);
  EXPECT_DOUBLE_EQ(messages[1].seconds(), 3.0);
  EXPECT_EQ(messages[1].severity, -1);
}

TEST(Collectors, MessagesReadTheSeverityWhenTheLogHasOne) {
  bb::Bytes log;
  bb::fmt(log, kMsg, 3 + 8 + 1 + 64, "MSG", "QBZ", "TimeUS,Severity,Message");
  bb::header(log, kMsg);
  bb::put<uint64_t>(log, 2'000'000);
  bb::put<uint8_t>(log, 3);
  bb::putStr(log, "Battery failsafe", 64);
  MessageCollector collector;
  walkLog(log, {&collector});
  const std::vector<LogMessage> messages = collector.take();
  ASSERT_EQ(messages.size(), 1u);
  EXPECT_EQ(messages[0].severity, 3);
  EXPECT_EQ(messages[0].message, "Battery failsafe");
}

TEST(Collectors, MessageTimestampIsInSecondsWithMicroseconds) {
  LogMessage message;
  message.timestamp_ns = 1'500'000'000;
  EXPECT_EQ(message.formatTimestamp(), "1.500000");
}

TEST(Collectors, ArmChanges) {
  bb::Bytes log;
  defineAll(log);
  arm(log, 1'000'000, 1, 0x1F, 0, 2);
  arm(log, 2'000'000, 0, 0, 1, 3);
  ArmCollector collector;
  walkLog(log, {&collector});
  const std::vector<ArmChange> changes = collector.take();
  ASSERT_EQ(changes.size(), 2u);
  EXPECT_TRUE(changes[0].armed);
  EXPECT_EQ(changes[0].checks, 0x1Fu);
  EXPECT_EQ(changes[0].method, 2);
  EXPECT_FALSE(changes[1].armed);
  EXPECT_TRUE(changes[1].forced);
}

TEST(Collectors, ModesAreNamedForTheVehicleEvenWhenItIsKnownLast) {
  bb::Bytes log;
  defineAll(log);
  mode(log, 1'000'000, 3, 1);
  mode(log, 2'000'000, 5, 0);
  ver(log, 3'000'000, 2);  // Copter
  ModeCollector modes;
  VehicleCollector vehicle;
  walkLog(log, {&modes, &vehicle});
  const ModeOverrides no_overrides;
  const std::vector<ModeChange> changes = modes.take(0, resolveModeOverride(no_overrides, vehicle.info()));
  ASSERT_EQ(changes.size(), 2u);
  EXPECT_EQ(changes[0].name, "AUTO");
  EXPECT_EQ(changes[0].reason, 1);
  EXPECT_EQ(changes[1].name, "LOITER");
}

TEST(Collectors, TimestampsMoveByTheOffsetGivenToTake) {
  bb::Bytes log;
  defineAll(log);
  msg(log, 1'000'000, "Init");
  bb::header(log, kGps);
  bb::put<uint64_t>(log, 1'000'000);
  bb::put<uint8_t>(log, 3);
  bb::put<uint32_t>(log, 100'000);
  bb::put<uint16_t>(log, 2200);

  MessageCollector boot, utc;
  GpsOffsetCollector gps;
  walkLog(log, {&boot, &utc, &gps});
  ASSERT_TRUE(gps.offset().has_value());
  EXPECT_EQ(boot.take()[0].timestamp_ns, 1'000'000'000);
  EXPECT_EQ(utc.take(*gps.offset())[0].timestamp_ns, 1'000'000'000 + *gps.offset());
}

TEST(Collectors, GpsOffsetUsesTheLeapSecondsOfItsDateAndKeepsTheMilliseconds) {
  bb::Bytes log;
  defineAll(log);
  bb::header(log, kGps);
  bb::put<uint64_t>(log, 1'000'000);  // 1 s of boot
  bb::put<uint8_t>(log, 3);
  bb::put<uint32_t>(log, 1'500);  // 1.5 s into week 1: January 1980, before the first leap second
  bb::put<uint16_t>(log, 1);
  GpsOffsetCollector gps;
  walkLog(log, {&gps});
  ASSERT_TRUE(gps.offset().has_value());
  EXPECT_EQ(*gps.offset(), (int64_t{315964800} + 604800 + 1 - 1) * 1'000'000'000 + 500'000'000);
}

TEST(Collectors, GpsOffsetFollowsTheLeapSecondOfNewYear2017) {
  // GPS week 1930 + 18 s is 2017-01-01T00:00:00 UTC, the first instant with 18 leap seconds; 16 s is the last second
  // of 2016 before the leap second, with 17.
  const std::optional<int64_t> before = gpsOffsetAt(16'000, 1930);
  const std::optional<int64_t> after = gpsOffsetAt(18'000, 1930);
  ASSERT_TRUE(before.has_value());
  ASSERT_TRUE(after.has_value());
  EXPECT_EQ(*before, (int64_t{1'483'228'799} - 1) * 1'000'000'000);
  EXPECT_EQ(*after, (int64_t{1'483'228'800} - 1) * 1'000'000'000);
}

TEST(Collectors, GpsRowsWithAnImpossibleTimeOfWeekOrAClockBehindTheBootAreSkipped) {
  bb::Bytes log;
  defineAll(log);
  gps(log, 1'000'000, 3, 604'800'000, 2200);  // one past the last millisecond of a week
  gps(log, 2'000'000'000'000'000, 3, 0, 1);   // 2e9 s of boot: GPS time would land before the boot
  gps(log, 3'000'000, 3, 200'000, 2200);      // the first usable row
  GpsOffsetCollector collector;
  walkLog(log, {&collector});
  ASSERT_TRUE(collector.offset().has_value());
  // GPS week 2200 + 200 s is 2022-03-06T00:03:20 GPS, 18 leap seconds ahead of UTC; the row is at 3 s of boot.
  EXPECT_EQ(*collector.offset(), (int64_t{1'646'524'982} - 3) * 1'000'000'000);
}

TEST(Collectors, ArmWithoutTheOptionalColumnsKeepsTheirDefaults) {
  bb::Bytes log;
  bb::fmt(log, kArm, 3 + 8 + 1, "ARM", "QB", "TimeUS,ArmState");
  bb::header(log, kArm);
  bb::put<uint64_t>(log, 1'000'000);
  bb::put<uint8_t>(log, 1);
  ArmCollector collector;
  walkLog(log, {&collector});
  const std::vector<ArmChange> changes = collector.take();
  ASSERT_EQ(changes.size(), 1u);
  EXPECT_TRUE(changes[0].armed);
  EXPECT_EQ(changes[0].checks, 0u);
  EXPECT_FALSE(changes[0].forced);
  EXPECT_EQ(changes[0].method, -1);
}

TEST(Collectors, ArmWithoutATimeColumnIsNotCollected) {
  bb::Bytes log;
  bb::fmt(log, kArm, 3 + 1, "ARM", "B", "ArmState");
  bb::header(log, kArm);
  bb::put<uint8_t>(log, 1);
  ArmCollector collector;
  walkLog(log, {&collector});
  EXPECT_TRUE(collector.take().empty());
}

TEST(Collectors, ArmAndModeTimestampsMoveByTheOffsetGivenToTake) {
  bb::Bytes log;
  defineAll(log);
  arm(log, 1'000'000, 1, 0, 0, 0);
  mode(log, 2'000'000, 3, 1);
  ArmCollector arms;
  ModeCollector modes;
  walkLog(log, {&arms, &modes});
  constexpr int64_t kOffset = 1'700'000'000'000'000'000;
  EXPECT_EQ(arms.take(kOffset)[0].timestamp_ns, 1'000'000'000 + kOffset);
  EXPECT_EQ(modes.take(kOffset, nullptr)[0].timestamp_ns, 2'000'000'000 + kOffset);
}

TEST(Collectors, EmbeddedFilesAreIndexedAndTheirContentStreamsFromTheLog) {
  bb::Bytes log;
  defineAll(log);
  file(log, "a.txt", 0, "Hello, ");
  file(log, "b.bin", 0, "xy");
  file(log, "a.txt", 7, "world");
  FileCollector collector;
  walkLog(log, {&collector});
  const std::vector<EmbeddedFile> files = collector.take();
  ASSERT_EQ(files.size(), 2u);
  const EmbeddedFile& a = files[0];
  EXPECT_EQ(a.name, "a.txt");
  EXPECT_EQ(a.size, 12u);
  EXPECT_EQ(a.gap_bytes, 0u);
  EXPECT_EQ(a.sha256.size(), 64u);

  std::string content;
  EXPECT_TRUE(streamEmbeddedFile(a, log.data(), log.size(), [&](const uint8_t* p, size_t n) {
    content.append(reinterpret_cast<const char*>(p), n);
    return true;
  }));
  EXPECT_EQ(content, "Hello, world");
}

TEST(Collectors, AFileWithAGapCannotBeStreamed) {
  bb::Bytes log;
  defineAll(log);
  file(log, "a.txt", 0, "abc");
  file(log, "a.txt", 10, "def");
  FileCollector collector;
  walkLog(log, {&collector});
  const std::vector<EmbeddedFile> files = collector.take();
  ASSERT_EQ(files.size(), 1u);
  EXPECT_EQ(files[0].gap_bytes, 7u);
  EXPECT_FALSE(streamEmbeddedFile(files[0], log.data(), log.size(), [](const uint8_t*, size_t) { return true; }));
}

// ---- Collectors next to a decode ----

namespace {

class RollCollector : public Collector {
 public:
  RollCollector(size_t limit, Action after) : limit_(limit), after_(after) {}

  bool wants(const MessageLayout& layout) override {
    return roll_.bind(layout);
  }
  Action onRow(const RowView& row) override {
    rolls.push_back(static_cast<int16_t>(roll_.read(row)));
    return rolls.size() >= limit_ ? after_ : Action::kContinue;
  }

  std::vector<int16_t> rolls;

 private:
  size_t limit_;
  Action after_;
  FieldBinding<int64_t> roll_{"ATT.Roll"};
};

class CountingSink : public TopicSink {
 public:
  size_t declareTopic(const TopicDecl&) override {
    return topics++;
  }
  bool append(size_t, int64_t, const SampleValue*, size_t) override {
    rows++;
    return true;
  }
  size_t topics = 0;
  size_t rows = 0;
};

}  // namespace

TEST(DecodeWithCollectors, TheSameWalkFeedsTheSinkAndTheCollectors) {
  bb::Bytes log;
  defineAll(log);
  msg(log, 1'000'000, "Init");
  att(log, 2'000'000, 1);
  mode(log, 3'000'000, 3, 0);
  ver(log, 4'000'000, 2);

  const ByteSpan span{log.data(), log.size()};
  const PrescanResult info = prescan(span);
  MessageCollector messages;
  ModeCollector modes;
  CountingSink sink;
  const DecodeResult result = decode(span, info, {}, sink, {&messages, &modes});
  const ModeOverrides no_overrides;
  const std::vector<LogMessage> log_messages = messages.take();
  const std::vector<ModeChange> mode_changes = modes.take(0, resolveModeOverride(no_overrides, info.vehicle));

  EXPECT_EQ(result.status, Status::kOk);
  EXPECT_EQ(sink.rows, 4u);  // MSG, ATT, MODE and VER are all topics
  ASSERT_EQ(log_messages.size(), 1u);
  EXPECT_EQ(log_messages[0].message, "Init");
  ASSERT_EQ(mode_changes.size(), 1u);
  EXPECT_EQ(mode_changes[0].name, "AUTO");
}

TEST(DecodeWithCollectors, ACollectorCanStopTheDecode) {
  bb::Bytes log;
  defineAll(log);
  for (int i = 0; i < 10; i++) {
    att(log, static_cast<uint64_t>(i) * 1000, static_cast<int16_t>(i));
  }
  const ByteSpan span{log.data(), log.size()};
  const PrescanResult info = prescan(span);
  RollCollector collector(3, Action::kStop);
  CountingSink sink;
  const DecodeResult result = decode(span, info, {}, sink, {&collector});
  EXPECT_EQ(result.status, Status::kStopped);
  EXPECT_EQ(collector.rolls.size(), 3u);
}

TEST(DecodeWithCollectors, MessagesWithoutATopicStillReachACollector) {
  bb::Bytes log;
  defineAll(log);
  file(log, "a.txt", 0, "abc");
  const ByteSpan span{log.data(), log.size()};
  const PrescanResult info = prescan(span);
  FileCollector files;
  CountingSink sink;
  decode(span, info, {}, sink, {&files});
  EXPECT_EQ(sink.rows, 0u);  // FILE is not a topic
  EXPECT_EQ(files.take().size(), 1u);
}

TEST(DecodeWithCollectors, ACollectorSeesTheSameLayoutAsInAWalk) {
  // A collector's wants() gets the FMT layout in both: nothing in it depends on what the walk reads later.
  struct LayoutProbe : Collector {
    bool wants(const MessageLayout& layout) override {
      if (layout.name == "ATT") {
        seen = layout;
      }
      return false;
    }
    Action onRow(const RowView&) override {
      return Action::kContinue;
    }
    MessageLayout seen;
  };
  bb::Bytes log;
  defineAll(log);
  att(log, 1, 0);
  const ByteSpan span{log.data(), log.size()};
  LayoutProbe in_walk;
  walkLog(log, {&in_walk});
  LayoutProbe in_decode;
  CountingSink sink;
  decode(span, prescan(span), {}, sink, {&in_decode});
  EXPECT_EQ(in_walk.seen.name, "ATT");
  EXPECT_TRUE(in_walk.seen.sameDefinition(in_decode.seen));
}
