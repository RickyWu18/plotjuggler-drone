#include "vehicle_model.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>

namespace {

using namespace pj_drone::trajectory;

TEST(VehicleModel, EntityFollowsTheVehicleFrame) {
  const auto e = vehicleEntity(VehicleModel::kQuadcopter, 0.5, VehicleFrame::kFrd, "drone", 42);
  EXPECT_EQ(e.frame_id, "drone");
  EXPECT_EQ(e.id, "drone");
  EXPECT_TRUE(e.frame_locked);
  EXPECT_EQ(e.lifetime_ns, 0);
  EXPECT_EQ(e.timestamp_ns, 42);
}

TEST(VehicleModel, QuadcopterRotorsSpanTheSizeAndSitAboveTheBody) {
  for (const VehicleFrame frame : {VehicleFrame::kFlu, VehicleFrame::kFrd}) {
    const auto e = vehicleEntity(VehicleModel::kQuadcopter, 2.0, frame, "q", 0);
    double max_x = 0;
    double rotor_z = 0;
    for (const auto& c : e.cylinders) {
      max_x = std::max(max_x, c.pose.position.x);
      if (c.size.z < 0.05) {  // a rotor disc, not a motor
        rotor_z = c.pose.position.z;
      }
    }
    EXPECT_NEAR(max_x, 2.0 / 2 * std::sqrt(0.5), 1e-9);  // motor on the diagonal, half the size from the centre
    // Up is +z in FLU and -z in FRD.
    EXPECT_GT(frame == VehicleFrame::kFlu ? rotor_z : -rotor_z, 0.0);
  }
}

TEST(VehicleModel, FixedWingSpanIsTheSizeAndItsNosePointsForward) {
  const auto e = vehicleEntity(VehicleModel::kFixedWing, 3.0, VehicleFrame::kFrd, "plane", 0);
  double tip = 0;
  for (const auto& c : e.cubes) {
    tip = std::max(tip, std::abs(c.pose.position.y) + c.size.y / 2);
  }
  EXPECT_DOUBLE_EQ(2 * tip, 3.0);
  const auto nose = std::max_element(e.cylinders.begin(), e.cylinders.end(), [](const auto& a, const auto& b) {
    return a.pose.position.x < b.pose.position.x;
  });
  ASSERT_NE(nose, e.cylinders.end());
  EXPECT_GT(nose->pose.position.x, 0.0);
  EXPECT_DOUBLE_EQ(nose->top_scale, 0.0);
}

/// Left is +y in FLU and -y in FRD; the left side is red, the right green, in either axes.
TEST(VehicleModel, LeftIsRedAndRightIsGreen) {
  for (const VehicleModel kind : {VehicleModel::kQuadcopter, VehicleModel::kFixedWing}) {
    for (const VehicleFrame frame : {VehicleFrame::kFlu, VehicleFrame::kFrd}) {
      const auto e = vehicleEntity(kind, 1.0, frame, "v", 0);
      const double left = frame == VehicleFrame::kFlu ? 1.0 : -1.0;
      int coloured = 0;
      const auto check = [&](const auto& shapes) {
        for (const auto& p : shapes) {
          const bool red = p.color.r > 200 && p.color.g < 100;
          const bool green = p.color.g > 150 && p.color.r < 100;
          if (red || green) {
            ++coloured;
            EXPECT_EQ(red, p.pose.position.y * left > 0);
          }
        }
      };
      check(e.cubes);
      check(e.cylinders);
      EXPECT_EQ(coloured, kind == VehicleModel::kQuadcopter ? 4 : 2);
    }
  }
}

TEST(VehicleModel, BodyIsOpaqueAndRotorsAreTranslucent) {
  const auto e = vehicleEntity(VehicleModel::kQuadcopter, 1.0, VehicleFrame::kFrd, "q", 0);
  for (const auto& c : e.cubes) {
    EXPECT_EQ(c.color.a, 255);
  }
  for (const auto& c : e.cylinders) {
    EXPECT_EQ(c.color.a < 255, c.size.z < 0.05);  // only the rotor discs
  }
}

TEST(VehicleModel, NoneDrawsNothing) {
  const auto e = vehicleEntity(VehicleModel::kNone, 1.0, VehicleFrame::kFlu, "x", 0);
  EXPECT_TRUE(e.cubes.empty());
  EXPECT_TRUE(e.cylinders.empty());
}

}  // namespace
