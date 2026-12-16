// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/extract.hpp"

#include <gtest/gtest.h>

#include <filesystem>

#include "bin_builder.hpp"
#include "compare_support.hpp"
#include "pj_drone_core/ardupilot_new/decode.hpp"
#include "pj_drone_core/ardupilot_new/prescan.hpp"
#include "pj_drone_core/io/mapped_file.hpp"

using namespace pj_drone::ardupilot_new;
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

void att(bb::Bytes& log, uint64_t time_us, int16_t roll) {
  bb::header(log, kAtt);
  bb::put<uint64_t>(log, time_us);
  bb::put<int16_t>(log, roll);
}

ExtractResult extractWith(const bb::Bytes& log, Want want, bool gps_time = false, std::vector<Collector*> custom = {}) {
  ExtractOptions options;
  options.want = want;
  options.use_gps_time = gps_time;
  return extract({log.data(), log.size()}, options, custom);
}

}  // namespace

TEST(Extract, WithoutAWantItStillLearnsTheLog) {
  bb::Bytes log;
  defineAll(log);
  att(log, 1, 0);
  const ExtractResult result = extractWith(log, Want::kNone);
  EXPECT_EQ(result.info.find("ATT")->count, 1u);
  EXPECT_TRUE(result.data.parameters.empty());
  EXPECT_TRUE(result.data.messages.empty());
}

TEST(Extract, ParametersKeepTheLastValueInTheOrderOfFirstAppearance) {
  bb::Bytes log;
  defineAll(log);
  parm(log, 1, "B_PARAM", 1.f);
  parm(log, 2, "A_PARAM", 2.f);
  parm(log, 3, "B_PARAM", 3.f);
  const Extracted data = extractWith(log, Want::kParameters).data;
  ASSERT_EQ(data.parameters.size(), 2u);
  EXPECT_EQ(data.parameters[0].name, "B_PARAM");
  EXPECT_DOUBLE_EQ(data.parameters[0].value, 3.0);
  EXPECT_EQ(data.parameters[1].name, "A_PARAM");
}

TEST(Extract, MessagesSkipEmptyTextAndKeepTheirTime) {
  bb::Bytes log;
  defineAll(log);
  msg(log, 1'000'000, "Init");
  msg(log, 2'000'000, "");
  msg(log, 3'000'000, "Armed");
  const Extracted data = extractWith(log, Want::kMessages).data;
  ASSERT_EQ(data.messages.size(), 2u);
  EXPECT_EQ(data.messages[0].message, "Init");
  EXPECT_EQ(data.messages[0].timestamp_ns, 1'000'000'000);
  EXPECT_DOUBLE_EQ(data.messages[1].seconds(), 3.0);
  EXPECT_EQ(data.messages[1].severity, -1);
}

TEST(Extract, ArmChanges) {
  bb::Bytes log;
  defineAll(log);
  arm(log, 1'000'000, 1, 0x1F, 0, 2);
  arm(log, 2'000'000, 0, 0, 1, 3);
  const Extracted data = extractWith(log, Want::kArm).data;
  ASSERT_EQ(data.arm_changes.size(), 2u);
  EXPECT_TRUE(data.arm_changes[0].armed);
  EXPECT_EQ(data.arm_changes[0].checks, 0x1Fu);
  EXPECT_EQ(data.arm_changes[0].method, 2);
  EXPECT_FALSE(data.arm_changes[1].armed);
  EXPECT_TRUE(data.arm_changes[1].forced);
}

TEST(Extract, ModesAreNamedForTheVehicleEvenWhenItIsKnownLast) {
  bb::Bytes log;
  defineAll(log);
  mode(log, 1'000'000, 3, 1);
  mode(log, 2'000'000, 5, 0);
  ver(log, 3'000'000, 2);  // Copter
  const Extracted data = extractWith(log, Want::kModes).data;
  ASSERT_EQ(data.mode_changes.size(), 2u);
  EXPECT_EQ(data.mode_changes[0].name, "AUTO");
  EXPECT_EQ(data.mode_changes[0].reason, 1);
  EXPECT_EQ(data.mode_changes[1].name, "LOITER");
}

TEST(Extract, TimestampsFollowTheGpsClockOnlyWhenAsked) {
  bb::Bytes log;
  defineAll(log);
  msg(log, 1'000'000, "Init");
  bb::header(log, kGps);
  bb::put<uint64_t>(log, 1'000'000);
  bb::put<uint8_t>(log, 3);
  bb::put<uint32_t>(log, 100'000);
  bb::put<uint16_t>(log, 2200);

  EXPECT_EQ(extractWith(log, Want::kMessages).data.messages[0].timestamp_ns, 1'000'000'000);
  const ExtractResult utc = extractWith(log, Want::kMessages, true);
  EXPECT_EQ(utc.data.messages[0].timestamp_ns, 1'000'000'000 + *utc.info.gps_offset_ns);
}

TEST(Extract, EmbeddedFilesAreIndexedAndTheirContentStreamsFromTheLog) {
  bb::Bytes log;
  defineAll(log);
  file(log, "a.txt", 0, "Hello, ");
  file(log, "b.bin", 0, "xy");
  file(log, "a.txt", 7, "world");
  const ExtractResult result = extractWith(log, Want::kFiles);
  ASSERT_EQ(result.data.files.size(), 2u);
  const EmbeddedFile& a = result.data.files[0];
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

TEST(Extract, AFileWithAGapCannotBeStreamed) {
  bb::Bytes log;
  defineAll(log);
  file(log, "a.txt", 0, "abc");
  file(log, "a.txt", 10, "def");
  const ExtractResult result = extractWith(log, Want::kFiles);
  ASSERT_EQ(result.data.files.size(), 1u);
  const EmbeddedFile& a = result.data.files[0];
  EXPECT_EQ(a.gap_bytes, 7u);
  EXPECT_FALSE(streamEmbeddedFile(a, log.data(), log.size(), [](const uint8_t*, size_t) { return true; }));
}

TEST(Extract, WantsCombine) {
  bb::Bytes log;
  defineAll(log);
  parm(log, 1, "P", 1.f);
  msg(log, 2, "text");
  arm(log, 3, 1, 0, 0, 0);
  const Extracted data = extractWith(log, Want::kParameters | Want::kMessages).data;
  EXPECT_EQ(data.parameters.size(), 1u);
  EXPECT_EQ(data.messages.size(), 1u);
  EXPECT_TRUE(data.arm_changes.empty());
}

// ---- Custom collectors ----

namespace {

/// Collects ATT.Roll (raw) and says what to do after `limit` rows.
class RollCollector : public Collector {
 public:
  RollCollector(size_t limit, Action after) : limit_(limit), after_(after) {}

  std::vector<std::string> names() const override {
    return {"ATT"};
  }
  void bind(const MessageSchema& schema) override {
    roll_ = schema.findField("Roll");
    bound_++;
  }
  Action onRow(const RowView& row) override {
    rolls.push_back(row.raw<int16_t>(roll_));
    times.push_back(row.rawTimestampNs());
    return rolls.size() >= limit_ ? after_ : Action::kContinue;
  }
  void finish(const LogInfo& info, ByteSpan) override {
    finished_with_rows = info.find("ATT") != nullptr ? info.find("ATT")->count : 0;
  }

  std::vector<int16_t> rolls;
  std::vector<int64_t> times;
  uint64_t finished_with_rows = 0;
  int bound_ = 0;

 private:
  size_t limit_;
  Action after_;
  int roll_ = -1;
};

bb::Bytes attLog(size_t rows) {
  bb::Bytes log;
  defineAll(log);
  for (size_t i = 0; i < rows; i++) {
    att(log, i * 1000, static_cast<int16_t>(i));
  }
  return log;
}

}  // namespace

TEST(ExtractCollector, GetsTheRowsOfItsMessagesBoundOnce) {
  const bb::Bytes log = attLog(5);
  RollCollector collector(100, Action::kContinue);
  const ExtractResult result = extractWith(log, Want::kNone, false, {&collector});
  EXPECT_EQ(collector.rolls, (std::vector<int16_t>{0, 1, 2, 3, 4}));
  EXPECT_EQ(collector.times[2], 2'000'000);
  EXPECT_EQ(collector.bound_, 1);
  EXPECT_EQ(collector.finished_with_rows, 5u);  // finish() sees the final LogInfo
  EXPECT_EQ(result.info.status, Status::kOk);
}

TEST(ExtractCollector, CanUnsubscribe) {
  const bb::Bytes log = attLog(10);
  RollCollector collector(3, Action::kUnsubscribe);
  const ExtractResult result = extractWith(log, Want::kNone, false, {&collector});
  EXPECT_EQ(collector.rolls.size(), 3u);
  EXPECT_EQ(result.info.find("ATT")->count, 10u);  // the walk went on
  EXPECT_EQ(result.info.status, Status::kOk);
}

TEST(ExtractCollector, CanStopTheWalk) {
  const bb::Bytes log = attLog(10);
  RollCollector collector(3, Action::kStopAll);
  const ExtractResult result = extractWith(log, Want::kNone, false, {&collector});
  EXPECT_EQ(result.info.status, Status::kStopped);
  EXPECT_EQ(collector.rolls.size(), 3u);
  EXPECT_LT(result.info.find("ATT")->count, 10u);
  EXPECT_EQ(collector.finished_with_rows, result.info.find("ATT")->count);
}

TEST(ExtractCollector, OthersKeepGoingWhenOneUnsubscribes) {
  const bb::Bytes log = attLog(6);
  RollCollector quick(2, Action::kUnsubscribe);
  RollCollector slow(100, Action::kContinue);
  extractWith(log, Want::kNone, false, {&quick, &slow});
  EXPECT_EQ(quick.rolls.size(), 2u);
  EXPECT_EQ(slow.rolls.size(), 6u);
}

TEST(ExtractCollector, AMessageNobodyNamedCostsNothingAndIsNotDelivered) {
  bb::Bytes log;
  defineAll(log);
  msg(log, 1, "text");
  RollCollector collector(100, Action::kContinue);
  extractWith(log, Want::kNone, false, {&collector});
  EXPECT_TRUE(collector.rolls.empty());
  EXPECT_EQ(collector.bound_, 1);  // bound at its FMT, though there was no row
}

// ---- Collectors next to a decode ----

namespace {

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
  const LogInfo info = prescan(span);
  ExtractOptions options;
  options.want = Want::kMessages | Want::kModes;
  BuiltinCollectors builtin(options);
  CountingSink sink;
  const DecodeResult result = decode(span, info, {}, sink, builtin.collectors());
  const Extracted data = builtin.take();

  EXPECT_EQ(result.status, Status::kOk);
  EXPECT_EQ(sink.rows, 4u);  // MSG, ATT, MODE and VER are all topics
  ASSERT_EQ(data.messages.size(), 1u);
  EXPECT_EQ(data.messages[0].message, "Init");
  ASSERT_EQ(data.mode_changes.size(), 1u);
  EXPECT_EQ(data.mode_changes[0].name, "AUTO");
}

TEST(DecodeWithCollectors, ACollectorCanStopTheDecode) {
  const bb::Bytes log = attLog(10);
  const ByteSpan span{log.data(), log.size()};
  const LogInfo info = prescan(span);
  RollCollector collector(3, Action::kStopAll);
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
  const LogInfo info = prescan(span);
  ExtractOptions options;
  options.want = Want::kFiles;
  BuiltinCollectors builtin(options);
  CountingSink sink;
  decode(span, info, {}, sink, builtin.collectors());
  EXPECT_EQ(sink.rows, 0u);  // FILE is not a topic
  EXPECT_EQ(builtin.take().files.size(), 1u);
}

// ---- Against the old parser, on a real log ----

TEST(ExtractMatchesOldParser, OnTheArduPilotTestLog) {
  const std::filesystem::path path = std::filesystem::path(PJ_REPO_ROOT) / "output.BIN";
  pj_drone::io::MappedFile mapped;
  if (!std::filesystem::exists(path) || !mapped.open(path)) {
    GTEST_SKIP() << path.string() << " is not there";
  }
  EXPECT_EQ(compare_support::describeExtractDifferences(mapped.data(), mapped.size(), false), "");
  EXPECT_EQ(compare_support::describeExtractDifferences(mapped.data(), mapped.size(), true), "");
}
