// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/collectors/mode_collector.hpp"

#include <gtest/gtest.h>

#include <string>
#include <utility>

using namespace pj_drone::ardupilot_new;

namespace {

VehicleInfo vehicle(VehicleType type, std::string firmware = "") {
  VehicleInfo info;
  info.type = type;
  info.firmware = std::move(firmware);
  return info;
}

}  // namespace

// ---- ModeOverride::appliesTo ----

TEST(ModeOverrideApplies, VehicleMustMatchWithHeliCountingAsCopter) {
  const ModeOverride copter{VehicleType::kCopter, "", {{0, "A"}}};
  EXPECT_TRUE(copter.appliesTo(vehicle(VehicleType::kCopter)));
  EXPECT_TRUE(copter.appliesTo(vehicle(VehicleType::kHeli)));
  EXPECT_FALSE(copter.appliesTo(vehicle(VehicleType::kPlane)));

  const ModeOverride any{std::nullopt, "", {{0, "A"}}};
  EXPECT_TRUE(any.appliesTo(vehicle(VehicleType::kUnknown)));
}

TEST(ModeOverrideApplies, MatchIsACaseInsensitiveSubstringOfTheFirmware) {
  const ModeOverride entry{std::nullopt, "mybuild", {{0, "A"}}};
  EXPECT_TRUE(entry.appliesTo(vehicle(VehicleType::kCopter, "ArduCopter MyBuild V4")));
  EXPECT_FALSE(entry.appliesTo(vehicle(VehicleType::kCopter, "ArduCopter V4")));
}

// ---- resolveModeOverride ----

TEST(ModeOverrideResolve, UserEntryBeatsTheBuiltInTableOfTheVehicle) {
  const ModeOverrides user = {ModeOverride{std::nullopt, "mybuild", {{0, "FOO"}}}};
  EXPECT_EQ(resolveModeOverride(user, vehicle(VehicleType::kCopter, "ArduCopter MyBuild V4")), &user[0]);

  const ModeOverride* builtin = resolveModeOverride(user, vehicle(VehicleType::kCopter, "ArduCopter V4"));
  ASSERT_NE(builtin, nullptr);
  EXPECT_NE(builtin, &user[0]);
  EXPECT_EQ(builtin->vehicle, VehicleType::kCopter);
}

TEST(ModeOverrideResolve, FirstApplicableUserEntryWins) {
  const ModeOverrides user = {
      ModeOverride{VehicleType::kPlane, "", {{0, "A"}}}, ModeOverride{VehicleType::kCopter, "", {{0, "B"}}},
      ModeOverride{std::nullopt, "", {{0, "C"}}}};
  EXPECT_EQ(resolveModeOverride(user, vehicle(VehicleType::kHeli)), &user[1]);  // Heli counts as Copter
  EXPECT_EQ(resolveModeOverride(user, vehicle(VehicleType::kRover)), &user[2]);
}

TEST(ModeOverrideResolve, UnknownVehicleOrWithoutTableHasNoNames) {
  EXPECT_EQ(resolveModeOverride({}, vehicle(VehicleType::kUnknown)), nullptr);
  EXPECT_EQ(resolveModeOverride({}, vehicle(VehicleType::kBlimp)), nullptr);
  EXPECT_EQ(resolveModeOverride({}, vehicle(VehicleType::kPeriph)), nullptr);
  EXPECT_NE(resolveModeOverride({}, vehicle(VehicleType::kHeli)), nullptr);
}
