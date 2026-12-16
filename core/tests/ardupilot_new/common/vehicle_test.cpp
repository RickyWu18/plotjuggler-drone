// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/common/vehicle.hpp"

#include <gtest/gtest.h>

using namespace pj_drone::ardupilot_new;

TEST(Vehicle, BuildIdWins) {
  VehicleDetector detector;
  detector.setBuildId(2);
  const VehicleInfo info = detector.info();
  EXPECT_EQ(info.type, VehicleType::kCopter);
  EXPECT_EQ(info.source, VehicleSource::kVerBuildId);
}

TEST(Vehicle, FirmwareStringIsUsedWithoutBuildId) {
  VehicleDetector detector;
  detector.setVerFirmware("ArduPlane V4.5.0");
  EXPECT_EQ(detector.info().type, VehicleType::kPlane);
  EXPECT_EQ(detector.info().source, VehicleSource::kVerFirmware);
}

TEST(Vehicle, DisagreeingSourcesPickNeither) {
  VehicleDetector detector;
  detector.setBuildId(2);
  detector.setVerFirmware("ArduPlane V4.5.0");
  const VehicleInfo info = detector.info();
  EXPECT_TRUE(info.conflict);
  EXPECT_EQ(info.type, VehicleType::kUnknown);
}

TEST(Vehicle, CustomFirmwareNamesTheOriginalInBrackets) {
  bool custom = false;
  EXPECT_EQ(vehicleFromFirmwareString("custom [ArduRover V4.0]", &custom), VehicleType::kRover);
  EXPECT_TRUE(custom);
}

TEST(Vehicle, OnlyTheFirstMessageNamingAFirmwareCounts) {
  VehicleDetector detector;
  detector.offerMessage("Init complete");
  detector.offerMessage("ArduCopter V4.5.0");
  detector.offerMessage("ArduPlane V4.5.0");
  EXPECT_EQ(detector.info().type, VehicleType::kCopter);
  EXPECT_EQ(detector.info().source, VehicleSource::kMsgFirmware);
}
