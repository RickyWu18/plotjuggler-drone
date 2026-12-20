// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot/collectors/vehicle_collector.hpp"

#include <gtest/gtest.h>

#include <string>
#include <utility>

#include "../bin_builder.hpp"
#include "pj_drone_core/ardupilot/walk/walk.hpp"

using namespace pj_drone::ardupilot;
namespace bb = bin_builder_new;

namespace {

constexpr uint8_t kVer = 13;
constexpr uint8_t kVerFirmwareOnly = 14;
constexpr uint8_t kMsg = 15;

void ver(bb::Bytes& log, uint8_t build_id, const std::string& firmware) {
  bb::header(log, kVer);
  bb::put<uint64_t>(log, 1);
  bb::put<uint8_t>(log, build_id);
  bb::putStr(log, firmware, 64);
}

void msg(bb::Bytes& log, const std::string& text) {
  bb::header(log, kMsg);
  bb::put<uint64_t>(log, 1);
  bb::putStr(log, text, 64);
}

/// The formats of VER (with and without BU, under ids of their own) and MSG.
bb::Bytes formats() {
  bb::Bytes log;
  bb::fmt(log, kVer, 3 + 8 + 1 + 64, "VER", "QBZ", "TimeUS,BU,FWS");
  bb::fmt(log, kMsg, 3 + 8 + 64, "MSG", "QZ", "TimeUS,Message");
  return log;
}

VehicleInfo detect(const bb::Bytes& log) {
  VehicleCollector vehicle;
  walk({log.data(), log.size()}, {&vehicle});
  return vehicle.info();
}

}  // namespace

TEST(Vehicle, BuildIdWins) {
  bb::Bytes log = formats();
  ver(log, 2, "");
  const VehicleInfo info = detect(log);
  EXPECT_EQ(info.type, VehicleType::kCopter);
  EXPECT_EQ(info.source, VehicleSource::kVerBuildId);
}

TEST(Vehicle, EveryBuildIdOfApVehicleTypeIsKnown) {
  const std::pair<uint8_t, VehicleType> table[] = {
      {1, VehicleType::kRover}, {2, VehicleType::kCopter}, {3, VehicleType::kPlane},  {4, VehicleType::kTracker},
      {7, VehicleType::kSub},   {9, VehicleType::kPeriph}, {12, VehicleType::kBlimp}, {13, VehicleType::kHeli},
  };
  for (const auto& [build_id, type] : table) {
    bb::Bytes log = formats();
    ver(log, build_id, "");
    EXPECT_EQ(detect(log).type, type) << int{build_id};
  }
}

TEST(Vehicle, AnUnknownBuildIdFallsBackToTheFirmwareString) {
  bb::Bytes log = formats();
  ver(log, 99, "ArduSub V4.5.0");
  const VehicleInfo info = detect(log);
  EXPECT_EQ(info.type, VehicleType::kSub);
  EXPECT_EQ(info.source, VehicleSource::kVerFirmware);
  EXPECT_FALSE(info.conflict);
}

TEST(Vehicle, EveryFirmwareNameIsKnown) {
  const std::pair<const char*, VehicleType> table[] = {
      {"ArduCopter V4.5.0", VehicleType::kCopter},      {"ArduPlane V4.5.0", VehicleType::kPlane},
      {"ArduRover V4.5.0", VehicleType::kRover},        {"ArduSub V4.5.0", VehicleType::kSub},
      {"AntennaTracker V4.5.0", VehicleType::kTracker}, {"Blimp V4.5.0", VehicleType::kBlimp},
  };
  for (const auto& [firmware, type] : table) {
    bb::Bytes log = formats();
    msg(log, firmware);
    EXPECT_EQ(detect(log).type, type) << firmware;
  }
}

TEST(Vehicle, HeliWithCopterFirmwareIsNotAConflict) {
  bb::Bytes log = formats();
  ver(log, 13, "ArduCopter V4.5.0");
  const VehicleInfo info = detect(log);
  EXPECT_FALSE(info.conflict);
  EXPECT_EQ(info.type, VehicleType::kHeli);
  EXPECT_EQ(vehicleFamily(info.type), VehicleType::kCopter);
}

TEST(Vehicle, AVerFirmwareStringThatNamesNoVehicleFallsBackToMsg) {
  bb::Bytes log = formats();
  ver(log, 99, "MyBoard V1");
  msg(log, "ArduPlane V4.5.0");
  const VehicleInfo info = detect(log);
  EXPECT_EQ(info.type, VehicleType::kPlane);
  EXPECT_EQ(info.source, VehicleSource::kMsgFirmware);
  EXPECT_EQ(info.firmware, "ArduPlane V4.5.0");
}

TEST(Vehicle, ALogWithoutVerOrFirmwareIsUnknown) {
  bb::Bytes log = formats();
  msg(log, "Init complete");
  const VehicleInfo info = detect(log);
  EXPECT_EQ(info.type, VehicleType::kUnknown);
  EXPECT_EQ(info.source, VehicleSource::kNone);
  EXPECT_STREQ(vehicleName(info.type), "Unknown");
}

TEST(Vehicle, FirmwareStringIsUsedWithoutBuildId) {
  bb::Bytes log;
  bb::fmt(log, kVerFirmwareOnly, 3 + 8 + 64, "VER", "QZ", "TimeUS,FWS");
  bb::header(log, kVerFirmwareOnly);
  bb::put<uint64_t>(log, 1);
  bb::putStr(log, "ArduPlane V4.5.0", 64);
  const VehicleInfo info = detect(log);
  EXPECT_EQ(info.type, VehicleType::kPlane);
  EXPECT_EQ(info.source, VehicleSource::kVerFirmware);
}

TEST(Vehicle, DisagreeingSourcesPickNeither) {
  bb::Bytes log = formats();
  ver(log, 2, "ArduPlane V4.5.0");
  const VehicleInfo info = detect(log);
  EXPECT_TRUE(info.conflict);
  EXPECT_EQ(info.type, VehicleType::kUnknown);
}

TEST(Vehicle, TheFirstVerWins) {
  bb::Bytes log = formats();
  ver(log, 2, "ArduCopter V4.5.0");
  ver(log, 3, "ArduPlane V4.5.0");  // a second boot joined to the log
  const VehicleInfo info = detect(log);
  EXPECT_EQ(info.type, VehicleType::kCopter);
  EXPECT_EQ(info.firmware, "ArduCopter V4.5.0");
}

TEST(Vehicle, CustomFirmwareNamesTheOriginalInBrackets) {
  bb::Bytes log = formats();
  msg(log, "custom [ArduRover V4.0]");
  const VehicleInfo info = detect(log);
  EXPECT_EQ(info.type, VehicleType::kRover);
  EXPECT_TRUE(info.custom);
}

TEST(Vehicle, OnlyTheFirstMessageNamingAFirmwareCounts) {
  bb::Bytes log = formats();
  msg(log, "Init complete");
  msg(log, "ArduCopter V4.5.0");
  msg(log, "ArduPlane V4.5.0");
  const VehicleInfo info = detect(log);
  EXPECT_EQ(info.type, VehicleType::kCopter);
  EXPECT_EQ(info.source, VehicleSource::kMsgFirmware);
}
