// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot/collectors/mode_collector.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <string>
#include <utility>
#include <vector>

using namespace pj_drone::ardupilot;

namespace {

VehicleInfo vehicle(VehicleType type, std::string firmware = "") {
  VehicleInfo info;
  info.type = type;
  info.firmware = std::move(firmware);
  return info;
}

}  // namespace

// ---- Built-in tables ----

TEST(BuiltinModeTables, NameTheModesOfEachVehicleByTheirDialectDescription) {
  const auto label = [](VehicleType type, int mode) { return modeLabel(resolveModeOverride({}, vehicle(type)), mode); };
  EXPECT_EQ(label(VehicleType::kCopter, 5), "LOITER");
  EXPECT_EQ(label(VehicleType::kHeli, 5), "LOITER");
  EXPECT_EQ(label(VehicleType::kPlane, 5), "FBWA");  // the XML <description>, not the enum name
  EXPECT_EQ(label(VehicleType::kCopter, 2), "ALT HOLD");
  EXPECT_EQ(label(VehicleType::kRover, 4), "HOLD");
  EXPECT_EQ(label(VehicleType::kSub, 19), "MANUAL");
  EXPECT_EQ(label(VehicleType::kTracker, 10), "AUTO");
  EXPECT_EQ(label(VehicleType::kCopter, 8), "Unknown(8)");  // a hole in the enum
  EXPECT_EQ(label(VehicleType::kBlimp, 0), "Unknown(0)");
  EXPECT_EQ(label(VehicleType::kPeriph, 0), "Unknown(0)");
  EXPECT_EQ(label(VehicleType::kUnknown, 0), "Unknown(0)");
}

TEST(BuiltinModeTables, AreOneWholeEntryPerVehicleWithAModeEnum) {
  const VehicleType vehicles[] = {
      VehicleType::kCopter, VehicleType::kPlane, VehicleType::kRover, VehicleType::kSub, VehicleType::kTracker};
  std::vector<const ModeOverride*> tables;
  for (const VehicleType type : vehicles) {
    const ModeOverride* table = resolveModeOverride({}, vehicle(type, "any firmware"));
    ASSERT_NE(table, nullptr) << vehicleName(type);
    EXPECT_EQ(table->vehicle, type) << vehicleName(type);
    EXPECT_TRUE(table->match.empty()) << vehicleName(type);
    EXPECT_FALSE(table->modes.empty()) << vehicleName(type);
    EXPECT_EQ(std::count(tables.begin(), tables.end(), table), 0) << vehicleName(type);
    tables.push_back(table);
  }
  EXPECT_EQ(resolveModeOverride({}, vehicle(VehicleType::kHeli)), tables[0]);
}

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

TEST(ModeOverrideResolve, AVehicleConflictGetsNoBuiltInTableButAUserMatchStillApplies) {
  VehicleInfo conflict = vehicle(VehicleType::kUnknown, "ArduCopter V4.5.0");
  conflict.conflict = true;
  conflict.from_build_id = VehicleType::kPlane;
  conflict.from_firmware = VehicleType::kCopter;
  EXPECT_EQ(resolveModeOverride({}, conflict), nullptr);
  EXPECT_EQ(modeLabel(nullptr, 5), "Unknown(5)");

  const ModeOverrides user = {ModeOverride{std::nullopt, "ArduCopter", {{5, "LOITER"}}}};
  EXPECT_EQ(modeLabel(resolveModeOverride(user, conflict), 5), "LOITER");
}

TEST(ModeOverrideResolve, AUserEntryIsTheWholeEnumNeverMixedWithTheBuiltInTable) {
  const VehicleInfo copter = vehicle(VehicleType::kCopter, "MyBuild [ArduCopter V4.5.0]");
  const ModeOverrides user = {ModeOverride{std::nullopt, "MyBuild", {{30, "FOO"}, {5, "MY_LOITER"}}}};
  const ModeOverride* resolved = resolveModeOverride(user, copter);
  ASSERT_EQ(resolved, &user[0]);
  EXPECT_EQ(modeLabel(resolved, 30), "FOO");
  EXPECT_EQ(modeLabel(resolved, 5), "MY_LOITER");   // replaces the built-in LOITER
  EXPECT_EQ(modeLabel(resolved, 6), "Unknown(6)");  // the built-in Copter table has RTL here, the entry does not
  EXPECT_EQ(modeLabel(resolveModeOverride({}, copter), 6), "RTL");
}
