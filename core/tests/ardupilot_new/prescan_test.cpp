// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/prescan.hpp"

#include <gtest/gtest.h>

#include "bin_builder.hpp"
#include "pj_drone_core/ardupilot_new/common/gps_time.hpp"

using namespace pj_drone::ardupilot_new;
namespace bb = bin_builder_new;

namespace {

constexpr uint8_t kImu = 11;
constexpr uint8_t kGps = 12;
constexpr uint8_t kVer = 13;
constexpr uint8_t kMsg = 14;
constexpr uint8_t kAtt = 15;

LogInfo scan(const bb::Bytes& log, const ScanOptions& options = {}) {
  return prescan({log.data(), log.size()}, options);
}

void imuRow(bb::Bytes& out, uint64_t time_us, uint8_t instance, float acc) {
  bb::header(out, kImu);
  bb::put<uint64_t>(out, time_us);
  bb::put<uint8_t>(out, instance);
  bb::put<float>(out, acc);
}

void imuFormat(bb::Bytes& out) {
  bb::fmt(out, kImu, 3 + 8 + 1 + 4, "IMU", "QBf", "TimeUS,I,AccX");
}

void attRow(bb::Bytes& out, uint64_t time_us, int16_t roll) {
  bb::header(out, kAtt);
  bb::put<uint64_t>(out, time_us);
  bb::put<int16_t>(out, roll);
}

void attFormat(bb::Bytes& out) {
  bb::fmt(out, kAtt, 3 + 8 + 2, "ATT", "Qc", "TimeUS,Roll");
}

}  // namespace

TEST(Prescan, EmptyLogGivesAnEmptyInfo) {
  const LogInfo info = scan({});
  EXPECT_EQ(info.status, Status::kOk);
  EXPECT_TRUE(info.messages.empty());
  EXPECT_EQ(info.find(kImu), nullptr);
}

TEST(Prescan, FmtBuildsTheSchema) {
  bb::Bytes log;
  imuFormat(log);
  const LogInfo info = scan(log);

  const MessageSchema* imu = info.find("IMU");
  ASSERT_NE(imu, nullptr);
  EXPECT_EQ(imu, info.find(kImu));
  EXPECT_EQ(imu->length, 16);
  EXPECT_EQ(imu->payload_size, 13);
  EXPECT_EQ(imu->time_field, 0);
  ASSERT_EQ(imu->fields.size(), 3u);
  EXPECT_EQ(imu->fields[0].name, "TimeUS");
  EXPECT_EQ(imu->fields[1].offset, 8);
  EXPECT_EQ(imu->fields[2].name, "AccX");
  EXPECT_EQ(imu->fields[2].type, ValueType::kFloat32);
  EXPECT_EQ(imu->count, 0u);
}

TEST(Prescan, CountsRowsAndTimeRange) {
  bb::Bytes log;
  imuFormat(log);
  imuRow(log, 1000, 0, 1.f);
  imuRow(log, 3000, 0, 2.f);
  imuRow(log, 2000, 0, 3.f);
  const LogInfo info = scan(log);
  const MessageSchema* imu = info.find("IMU");
  ASSERT_NE(imu, nullptr);
  EXPECT_EQ(imu->count, 3u);
  EXPECT_EQ(imu->first_time_ns, 1'000'000);
  EXPECT_EQ(imu->last_time_ns, 2'000'000);  // the last row in log order
}

TEST(Prescan, TheEndOfTheLogIsTheTimeOfItsLastDataRow) {
  bb::Bytes log;
  imuFormat(log);
  attFormat(log);
  imuRow(log, 5000, 0, 1.f);
  attRow(log, 9000, 0);
  imuRow(log, 7000, 0, 1.f);  // log order, not the largest time
  EXPECT_EQ(scan(log).last_time_ns, 7'000'000);
  EXPECT_EQ(scan({}).last_time_ns, 0);
}

TEST(Prescan, UnitsAndScalesResolveFromUnitMultFmtu) {
  bb::Bytes log;
  bb::metaFormats(log);
  imuFormat(log);
  bb::unit(log, 's', "s");
  bb::unit(log, 'o', "m/s/s");
  bb::mult(log, 'F', 1e-6);
  bb::fmtu(log, kImu, "s#o", "F--");
  imuRow(log, 1000, 0, 1.f);

  const LogInfo info = scan(log);
  const MessageSchema* imu = info.find("IMU");
  ASSERT_NE(imu, nullptr);
  EXPECT_EQ(imu->fields[0].unit, "s");
  EXPECT_DOUBLE_EQ(imu->fields[0].scale, 1e-6);
  EXPECT_EQ(imu->fields[0].type, ValueType::kFloat64);
  EXPECT_EQ(imu->fields[2].unit, "m/s/s");
  EXPECT_DOUBLE_EQ(imu->fields[2].scale, 1.0);
  EXPECT_EQ(imu->fields[2].type, ValueType::kFloat32);
}

TEST(Prescan, FmtuAndUnitRowsAfterTheDataStillCount) {
  bb::Bytes log;
  bb::metaFormats(log);
  imuFormat(log);
  imuRow(log, 1000, 0, 1.f);
  bb::unit(log, 'o', "m/s/s");
  bb::fmtu(log, kImu, "s#o", "F--");

  const LogInfo info = scan(log);
  const MessageSchema* imu = info.find("IMU");
  ASSERT_NE(imu, nullptr);
  EXPECT_EQ(imu->fields[2].unit, "m/s/s");
  EXPECT_DOUBLE_EQ(imu->fields[0].scale, 1e-6);
}

TEST(Prescan, FmtuBeforeItsFmtIsKept) {
  bb::Bytes log;
  bb::metaFormats(log);
  bb::fmtu(log, kImu, "s#o", "F--");
  imuFormat(log);

  const LogInfo info = scan(log);
  const MessageSchema* imu = info.find("IMU");
  ASSERT_NE(imu, nullptr);
  EXPECT_EQ(imu->fields[1].unit_id, '#');
}

TEST(Prescan, ImplicitScalesOfLegacyFormats) {
  bb::Bytes log;
  attFormat(log);
  attRow(log, 1, 150);
  const LogInfo info = scan(log);
  const MessageSchema* att = info.find("ATT");
  ASSERT_NE(att, nullptr);
  EXPECT_DOUBLE_EQ(att->fields[1].scale, 1e-2);
  EXPECT_EQ(att->fields[1].type, ValueType::kFloat64);
}

TEST(Prescan, InstancesAreCollectedAscending) {
  bb::Bytes log;
  imuFormat(log);
  imuRow(log, 1, 2, 0.f);
  imuRow(log, 2, 0, 0.f);
  imuRow(log, 3, 2, 0.f);
  const LogInfo info = scan(log);
  const MessageSchema* imu = info.find("IMU");
  ASSERT_NE(imu, nullptr);
  EXPECT_EQ(imu->instance_field, 1);
  EXPECT_EQ(imu->instances, (std::vector<uint8_t>{0, 2}));
}

TEST(Prescan, InstanceColumnIsFoundByItsFmtuUnit) {
  bb::Bytes log;
  bb::metaFormats(log);
  bb::fmt(log, 20, 3 + 8 + 1 + 4, "BARO", "QBf", "TimeUS,Sensor,Press");
  bb::fmtu(log, 20, "s#P", "F--");
  bb::header(log, 20);
  bb::put<uint64_t>(log, 1);
  bb::put<uint8_t>(log, 3);
  bb::put<float>(log, 1.f);

  const LogInfo info = scan(log);
  const MessageSchema* baro = info.find("BARO");
  ASSERT_NE(baro, nullptr);
  EXPECT_EQ(baro->instance_field, 1);
  EXPECT_EQ(baro->instances, (std::vector<uint8_t>{3}));
}

TEST(Prescan, MessageWithoutInstanceColumnHasNoInstances) {
  bb::Bytes log;
  attFormat(log);
  attRow(log, 1, 0);
  const LogInfo info = scan(log);
  const MessageSchema* att = info.find("ATT");
  ASSERT_NE(att, nullptr);
  EXPECT_EQ(att->instance_field, -1);
  EXPECT_TRUE(att->instances.empty());
}

TEST(Prescan, GpsOffsetComesFromTheFirstFixedRow) {
  bb::Bytes log;
  bb::fmt(log, kGps, 3 + 8 + 1 + 4 + 2, "GPS", "QBIH", "TimeUS,Status,GMS,GWk");
  const auto row = [&](uint64_t time_us, uint8_t status, uint32_t ms, uint16_t week) {
    bb::header(log, kGps);
    bb::put<uint64_t>(log, time_us);
    bb::put<uint8_t>(log, status);
    bb::put<uint32_t>(log, ms);
    bb::put<uint16_t>(log, week);
  };
  row(1'000'000, 2, 100'000, 2200);  // no 3D fix yet
  row(2'000'000, 3, 200'000, 2200);
  row(3'000'000, 3, 300'000, 2200);  // the first fixed row decides

  const LogInfo info = scan(log);
  ASSERT_TRUE(info.gps_offset_ns.has_value());
  EXPECT_EQ(*info.gps_offset_ns, gpsToUnixNs(2200, 200'000) - 2'000'000'000);
}

TEST(Prescan, NoValidGpsMeansNoOffset) {
  bb::Bytes log;
  bb::fmt(log, kGps, 3 + 8 + 1 + 4 + 2, "GPS", "QBIH", "TimeUS,Status,GMS,GWk");
  bb::header(log, kGps);
  bb::put<uint64_t>(log, 1);
  bb::put<uint8_t>(log, 3);
  bb::put<uint32_t>(log, 100);
  bb::put<uint16_t>(log, 0);  // week 0: no GPS time yet
  EXPECT_FALSE(scan(log).gps_offset_ns.has_value());
}

TEST(Prescan, VehicleComesFromVerAndMsg) {
  bb::Bytes log;
  bb::fmt(log, kMsg, 3 + 8 + 64, "MSG", "QZ", "TimeUS,Message");
  bb::fmt(log, kVer, 3 + 8 + 1 + 64, "VER", "QBZ", "TimeUS,BU,FWS");
  bb::header(log, kMsg);
  bb::put<uint64_t>(log, 1);
  bb::putStr(log, "Init complete", 64);
  bb::header(log, kVer);
  bb::put<uint64_t>(log, 2);
  bb::put<uint8_t>(log, 3);
  bb::putStr(log, "ArduPlane V4.5.0", 64);

  const LogInfo info = scan(log);
  EXPECT_EQ(info.vehicle.type, VehicleType::kPlane);
  EXPECT_EQ(info.vehicle.source, VehicleSource::kVerBuildId);
  EXPECT_EQ(info.vehicle.firmware, "ArduPlane V4.5.0");
}

TEST(Prescan, MetaMessagesAreMarked) {
  bb::Bytes log;
  bb::metaFormats(log);
  const LogInfo info = scan(log);
  ASSERT_NE(info.find("UNIT"), nullptr);
  EXPECT_EQ(info.find("UNIT")->role, MessageRole::kUnit);
  EXPECT_EQ(info.find("MULT")->role, MessageRole::kMult);
  EXPECT_EQ(info.find("FMTU")->role, MessageRole::kFmtu);
}

TEST(Prescan, GarbageBetweenPacketsIsSkipped) {
  bb::Bytes log;
  imuFormat(log);
  imuRow(log, 1, 0, 0.f);
  log.insert(log.end(), {0x00, 0xA3, 0x11, 0x22});  // junk, including a lone first magic byte
  imuRow(log, 2, 0, 0.f);

  const LogInfo info = scan(log);
  EXPECT_EQ(info.find("IMU")->count, 2u);
  EXPECT_EQ(info.skipped_bytes, 4u);
}

TEST(Prescan, TruncatedLastPacketIsDropped) {
  bb::Bytes log;
  imuFormat(log);
  imuRow(log, 1, 0, 0.f);
  imuRow(log, 2, 0, 0.f);
  log.resize(log.size() - 5);
  EXPECT_EQ(scan(log).find("IMU")->count, 1u);
}

TEST(Prescan, TruncatedFmtEndsTheWalk) {
  bb::Bytes log;
  imuFormat(log);
  log.resize(log.size() - 10);
  const LogInfo info = scan(log);
  EXPECT_EQ(info.status, Status::kOk);
  EXPECT_TRUE(info.messages.empty());
}

TEST(Prescan, RedefiningAnIdKeepsTheFirstDefinition) {
  bb::Bytes log;
  imuFormat(log);
  imuRow(log, 1, 0, 0.f);
  imuFormat(log);                                                    // identical: harmless
  bb::fmt(log, kImu, 3 + 8 + 1 + 4, "IMU", "QBf", "TimeUS,I,AccY");  // different labels
  imuRow(log, 2, 0, 0.f);

  const LogInfo info = scan(log);
  EXPECT_EQ(info.fmt_conflicts, 1u);
  EXPECT_EQ(info.find(kImu)->fields[2].name, "AccX");
  EXPECT_EQ(info.find(kImu)->count, 2u);
}

TEST(Prescan, PacketsOfAnUndefinedIdAreSkipped) {
  bb::Bytes log;
  bb::header(log, 99);
  bb::put<uint64_t>(log, 1);
  imuFormat(log);
  imuRow(log, 1, 0, 0.f);
  const LogInfo info = scan(log);
  EXPECT_EQ(info.find(kImu)->count, 1u);
  EXPECT_EQ(info.skipped_bytes, 11u);
}

TEST(Prescan, ProgressCanCancel) {
  bb::Bytes log;
  imuFormat(log);
  for (uint64_t i = 0; i < 1000; i++) {
    imuRow(log, i, 0, 0.f);
  }
  size_t calls = 0;
  ScanOptions options;
  options.progress = [&](size_t, size_t) { return ++calls < 3; };

  const LogInfo info = scan(log, options);
  EXPECT_EQ(info.status, Status::kCancelled);
  EXPECT_EQ(calls, 3u);
  EXPECT_LT(info.find(kImu)->count, 1000u);
}
