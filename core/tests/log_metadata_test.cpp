// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot/log_metadata.hpp"

#include <gtest/gtest.h>

namespace {

namespace ap = pj_drone::ardupilot;

TEST(LogMetadata, BuiltinTablesCarryTheirCommit) {
  for (ap::VehicleType vehicle :
       {ap::VehicleType::kCopter, ap::VehicleType::kPlane, ap::VehicleType::kRover, ap::VehicleType::kSub}) {
    const auto* metadata = ap::builtinLogMetadata(vehicle);
    ASSERT_NE(metadata, nullptr) << ap::vehicleName(vehicle);
    EXPECT_EQ(metadata->git_sha.size(), 40U) << ap::vehicleName(vehicle);
    ASSERT_TRUE(metadata->messages.count("ATT")) << ap::vehicleName(vehicle);
    EXPECT_FALSE(metadata->messages.at("ATT").description.empty());
    EXPECT_FALSE(metadata->messages.at("ATT").fields.empty());
  }
}

TEST(LogMetadata, BuiltinFieldsCarryTheirUnit) {
  const auto* copter = ap::builtinLogMetadata(ap::VehicleType::kCopter);
  ASSERT_NE(copter, nullptr);
  EXPECT_EQ(copter->messages.at("ATT").fields.at("Roll").unit, "deg");
  EXPECT_FALSE(copter->messages.at("ATT").fields.at("Roll").description.empty());
  EXPECT_EQ(copter->messages.at("ATT").fields.at("AEKF").unit, "");
}

TEST(LogMetadata, HeliUsesCopterAndOthersHaveNoTable) {
  EXPECT_EQ(ap::builtinLogMetadata(ap::VehicleType::kHeli), ap::builtinLogMetadata(ap::VehicleType::kCopter));
  for (ap::VehicleType vehicle :
       {ap::VehicleType::kUnknown, ap::VehicleType::kTracker, ap::VehicleType::kPeriph, ap::VehicleType::kBlimp}) {
    EXPECT_EQ(ap::builtinLogMetadata(vehicle), nullptr) << ap::vehicleName(vehicle);
  }
}

TEST(LogMetadata, FindsTheMessageOfAnInstanceGroup) {
  ap::LogMetadata metadata;
  metadata.messages["GPS"].description = "GPS data";
  metadata.messages["ATT"].description = "attitude";

  ASSERT_NE(ap::findMessageMetadata(metadata, "GPS/0"), nullptr);
  EXPECT_EQ(ap::findMessageMetadata(metadata, "GPS/0")->description, "GPS data");
  EXPECT_EQ(ap::findMessageMetadata(metadata, "GPS/#1")->description, "GPS data");
  EXPECT_EQ(ap::findMessageMetadata(metadata, "ATT")->description, "attitude");
  EXPECT_EQ(ap::findMessageMetadata(metadata, "BARO"), nullptr);
  EXPECT_EQ(ap::findMessageMetadata(metadata, ""), nullptr);
}

}  // namespace
