#include <gtest/gtest.h>

#include <cstdint>
#include <limits>
#include <numbers>
#include <vector>

#include "trajectory_builder.hpp"

namespace {

using namespace pj_drone::trajectory;

constexpr int64_t kSec = 1'000'000'000;

Series series(std::vector<double> values, int64_t t0 = 0, int64_t step = kSec) {
  Series s;
  for (size_t i = 0; i < values.size(); ++i) {
    s.t.push_back(t0 + static_cast<int64_t>(i) * step);
  }
  s.v = std::move(values);
  return s;
}

Inputs positions(const std::vector<double>& x, const std::vector<double>& y, const std::vector<double>& z) {
  Inputs in;
  in.pos[0] = series(x);
  in.pos[1] = series(y);
  in.pos[2] = series(z);
  return in;
}

/// v_world = R(q) * v_vehicle.
Vec3 rotate(const Quat& q, const Vec3& v) {
  const Quat p{v.x, v.y, v.z, 0};
  const Quat r = q * p * Quat{-q.x, -q.y, -q.z, q.w};
  return {r.x, r.y, r.z};
}

void expectNear(const Vec3& actual, const Vec3& expected, double tol = 1e-9) {
  EXPECT_NEAR(actual.x, expected.x, tol);
  EXPECT_NEAR(actual.y, expected.y, tol);
  EXPECT_NEAR(actual.z, expected.z, tol);
}

TEST(Trajectory, NedPositionIsShownInEnu) {
  Config c;
  c.origin_mode = OriginMode::kNone;
  const Result r = buildTrajectory(c, positions({1, 1}, {2, 2}, {3, 3}));
  ASSERT_TRUE(r.error.empty()) << r.error;
  ASSERT_EQ(r.samples.size(), 2u);
  expectNear(r.samples[0].position, {2, 1, -3});
}

TEST(Trajectory, EnuInputInCentimetres) {
  Config c;
  c.origin_mode = OriginMode::kNone;
  c.axes = WorldAxes::kEnu;
  c.length_unit = LengthUnit::kCentimetre;
  const Result r = buildTrajectory(c, positions({100, 100}, {200, 200}, {300, 300}));
  ASSERT_TRUE(r.error.empty()) << r.error;
  expectNear(r.samples[0].position, {1, 2, 3});
}

TEST(Trajectory, FeetToMetres) {
  Config c;
  c.origin_mode = OriginMode::kNone;
  c.length_unit = LengthUnit::kFoot;
  const Result r = buildTrajectory(c, positions({10, 10}, {0, 0}, {0, 0}));
  ASSERT_TRUE(r.error.empty()) << r.error;
  expectNear(r.samples[0].position, {0, 3.048, 0});
}

TEST(Trajectory, AutoOriginStartsAtTheFirstSample) {
  Config c;
  const Result r = buildTrajectory(c, positions({5, 6}, {7, 7}, {-1, -1}));
  ASSERT_TRUE(r.error.empty()) << r.error;
  expectNear(r.samples[0].position, {0, 0, 0});
  expectNear(r.samples[1].position, {0, 1, 0});
  expectNear(r.anchor, {5, 7, -1});
}

TEST(Trajectory, CartesianAnchorIsNedMetresWhateverTheInputAxesAndUnit) {
  Config c;
  c.axes = WorldAxes::kEnu;
  c.length_unit = LengthUnit::kCentimetre;
  const Result r = buildTrajectory(c, positions({100, 100}, {200, 200}, {300, 300}));
  ASSERT_TRUE(r.error.empty()) << r.error;
  expectNear(r.anchor, {2, 1, -3});
}

TEST(Trajectory, ExistingAnchorIsSharedAcrossInputUnits) {
  Config c;
  c.anchor = Vec3{2, 1, -3};  // NED metres
  c.origin_mode = OriginMode::kNone;
  c.axes = WorldAxes::kEnu;
  c.length_unit = LengthUnit::kCentimetre;
  const Result r = buildTrajectory(c, positions({100, 100}, {300, 300}, {300, 300}));
  ASSERT_TRUE(r.error.empty()) << r.error;
  expectNear(r.anchor, {2, 1, -3});
  expectNear(r.samples[0].position, {0, 1, 0});  // 1 m north of the anchor, in ENU
}

TEST(Trajectory, ExistingWgs84AnchorReplacesTheOriginMode) {
  Config c;
  c.position_kind = PositionKind::kWgs84;
  c.origin_mode = OriginMode::kNone;
  c.anchor = Vec3{25.0, 121.5, 0};
  const Result r = buildTrajectory(c, positions({25.0, 25.0}, {121.5, 121.5}, {10, 10}));
  ASSERT_TRUE(r.error.empty()) << r.error;
  expectNear(r.samples[0].position, {0, 0, 10}, 1e-6);
}

TEST(Trajectory, CustomOriginUsesTheInputAxesAndUnit) {
  Config c;
  c.axes = WorldAxes::kEnu;
  c.length_unit = LengthUnit::kMillimetre;
  c.origin_mode = OriginMode::kCustom;
  c.custom_origin = {1000, 0, 0};  // 1 m east
  const Result r = buildTrajectory(c, positions({3000, 3000}, {0, 0}, {0, 0}));
  ASSERT_TRUE(r.error.empty()) << r.error;
  expectNear(r.samples[0].position, {2, 0, 0});
}

TEST(Trajectory, Wgs84NeedsAnOrigin) {
  Config c;
  c.position_kind = PositionKind::kWgs84;
  c.origin_mode = OriginMode::kNone;
  EXPECT_FALSE(buildTrajectory(c, positions({25, 25}, {121, 121}, {0, 0})).error.empty());
}

TEST(Trajectory, Wgs84NorthAndUp) {
  Config c;
  c.position_kind = PositionKind::kWgs84;
  const Result r = buildTrajectory(c, positions({25.0, 25.001}, {121.5, 121.5}, {10, 30}));
  ASSERT_TRUE(r.error.empty()) << r.error;
  expectNear(r.samples[0].position, {0, 0, 0});
  EXPECT_NEAR(r.samples[1].position.x, 0.0, 1e-6);
  EXPECT_NEAR(r.samples[1].position.y, 110.8, 0.5);  // 0.001 deg of latitude at 25 deg
  EXPECT_NEAR(r.samples[1].position.z, 20.0, 0.01);
}

TEST(Trajectory, Wgs84DegE7WithAltitudeInMillimetres) {
  Config c;
  c.position_kind = PositionKind::kWgs84;
  c.geo_unit = GeoUnit::kDegE7;
  c.length_unit = LengthUnit::kMillimetre;
  const Result r = buildTrajectory(c, positions({250000000, 250010000}, {1215000000, 1215000000}, {10000, 30000}));
  ASSERT_TRUE(r.error.empty()) << r.error;
  expectNear(r.anchor, {25.0, 121.5, 10.0}, 1e-9);  // the anchor is in degrees and metres, whatever the input units
  expectNear(r.samples[0].position, {0, 0, 0});
  EXPECT_NEAR(r.samples[1].position.y, 110.8, 0.5);  // 0.001 deg of latitude at 25 deg
  EXPECT_NEAR(r.samples[1].position.z, 20.0, 0.01);
}

TEST(Trajectory, Wgs84RadiansAndCustomFactorMatchDegrees) {
  Config deg;
  deg.position_kind = PositionKind::kWgs84;
  const Result expected = buildTrajectory(deg, positions({25.0, 25.001}, {121.5, 121.5}, {10, 30}));
  ASSERT_TRUE(expected.error.empty()) << expected.error;

  Config rad = deg;
  rad.geo_unit = GeoUnit::kRadian;
  Config custom = deg;
  custom.geo_unit = GeoUnit::kCustom;
  custom.geo_scale = 1e-7;
  const Result from_rad = buildTrajectory(
      rad, positions(
               {25.0 * std::numbers::pi / 180, 25.001 * std::numbers::pi / 180},
               {121.5 * std::numbers::pi / 180, 121.5 * std::numbers::pi / 180}, {10, 30}));
  const Result from_custom =
      buildTrajectory(custom, positions({250000000, 250010000}, {1215000000, 1215000000}, {10, 30}));
  ASSERT_TRUE(from_rad.error.empty()) << from_rad.error;
  ASSERT_TRUE(from_custom.error.empty()) << from_custom.error;
  expectNear(from_rad.samples[1].position, expected.samples[1].position, 1e-6);
  expectNear(from_custom.samples[1].position, expected.samples[1].position, 1e-6);
}

TEST(Trajectory, CustomLengthFactor) {
  Config c;
  c.origin_mode = OriginMode::kNone;
  c.length_unit = LengthUnit::kCustom;
  c.length_scale = 0.5;
  const Result r = buildTrajectory(c, positions({10, 10}, {0, 0}, {0, 0}));
  ASSERT_TRUE(r.error.empty()) << r.error;
  expectNear(r.samples[0].position, {0, 5, 0});
}

TEST(Trajectory, CustomAngleFactor) {
  // 400 gradians in a turn: 100 gradians is a quarter turn, the same as heading 90 degrees.
  Config c;
  c.attitude_kind = AttitudeKind::kHeading;
  c.angle_unit = AngleUnit::kCustom;
  c.angle_scale = std::numbers::pi / 200.0;
  Inputs in = positions({0, 0}, {0, 0}, {0, 0});
  in.att[0] = series({100, 100});
  const Result r = buildTrajectory(c, in);
  ASSERT_TRUE(r.error.empty()) << r.error;
  expectNear(rotate(r.samples[0].orientation, {1, 0, 0}), {1, 0, 0});  // forward = east
}

TEST(Trajectory, ZeroOrNonFiniteFactorIsRefused) {
  Config c;
  c.length_unit = LengthUnit::kCustom;
  c.length_scale = 0.0;
  EXPECT_FALSE(buildTrajectory(c, positions({0, 1}, {0, 0}, {0, 0})).error.empty());
  c.length_scale = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(buildTrajectory(c, positions({0, 1}, {0, 0}, {0, 0})).error.empty());
}

TEST(Trajectory, UnusedCustomFactorIsIgnored) {
  Config c;
  c.geo_unit = GeoUnit::kCustom;  // Cartesian input: the latitude factor does not apply
  c.geo_scale = 0.0;
  c.angle_unit = AngleUnit::kCustom;  // no attitude: the angle factor does not apply
  c.angle_scale = 0.0;
  EXPECT_TRUE(buildTrajectory(c, positions({0, 1}, {0, 0}, {0, 0})).error.empty());
}

TEST(Trajectory, NoAttitudeFacesNorthLevel) {
  Config c;
  const Result r = buildTrajectory(c, positions({0, 0}, {0, 0}, {0, 0}));
  ASSERT_TRUE(r.error.empty()) << r.error;
  expectNear(rotate(r.samples[0].orientation, {1, 0, 0}), {0, 1, 0});   // forward = north
  expectNear(rotate(r.samples[0].orientation, {0, 0, 1}), {0, 0, -1});  // FRD z = down
}

TEST(Trajectory, HeadingEastWithFluVehicle) {
  Config c;
  c.attitude_kind = AttitudeKind::kHeading;
  c.angle_unit = AngleUnit::kDegree;
  c.vehicle_frame = VehicleFrame::kFlu;
  Inputs in = positions({0, 0}, {0, 0}, {0, 0});
  in.att[0] = series({90, 90});
  const Result r = buildTrajectory(c, in);
  ASSERT_TRUE(r.error.empty()) << r.error;
  const Quat& q = r.samples[0].orientation;
  expectNear(rotate(q, {1, 0, 0}), {1, 0, 0});  // forward = east
  expectNear(rotate(q, {0, 1, 0}), {0, 1, 0});  // left = north
  expectNear(rotate(q, {0, 0, 1}), {0, 0, 1});  // up = up
}

TEST(Trajectory, RollRightPointsTheRightWingDown) {
  Config c;
  c.attitude_kind = AttitudeKind::kRpy;
  Inputs in = positions({0, 0}, {0, 0}, {0, 0});
  in.att[0] = series({std::numbers::pi / 2, std::numbers::pi / 2});
  in.att[1] = series({0, 0});
  in.att[2] = series({0, 0});
  const Result r = buildTrajectory(c, in);
  ASSERT_TRUE(r.error.empty()) << r.error;
  expectNear(rotate(r.samples[0].orientation, {0, 1, 0}), {0, 0, -1});
}

TEST(Trajectory, QuaternionOrdersAgree) {
  // 90 deg yaw (east) as a world -> body quaternion, w = x = 0.
  const double s = std::numbers::sqrt2 / 2;
  Config wxyz;
  wxyz.attitude_kind = AttitudeKind::kQuaternion;
  Inputs a = positions({0, 0}, {0, 0}, {0, 0});
  a.att[0] = series({s, s});
  a.att[1] = series({0, 0});
  a.att[2] = series({0, 0});
  a.att[3] = series({s, s});
  Config xyzw = wxyz;
  xyzw.quat_order = QuatOrder::kXyzw;
  Inputs b = positions({0, 0}, {0, 0}, {0, 0});
  b.att[0] = series({0, 0});
  b.att[1] = series({0, 0});
  b.att[2] = series({s, s});
  b.att[3] = series({s, s});
  const Result ra = buildTrajectory(wxyz, a);
  const Result rb = buildTrajectory(xyzw, b);
  ASSERT_TRUE(ra.error.empty() && rb.error.empty());
  expectNear(rotate(ra.samples[0].orientation, {1, 0, 0}), {1, 0, 0});
  expectNear(rotate(rb.samples[0].orientation, {1, 0, 0}), {1, 0, 0});
}

TEST(Trajectory, ZeroQuaternionIsDropped) {
  Config c;
  c.attitude_kind = AttitudeKind::kQuaternion;
  Inputs in = positions({0, 0, 0}, {0, 0, 0}, {0, 0, 0});
  in.att[0] = series({1, 0, 1});
  in.att[1] = series({0, 0, 0});
  in.att[2] = series({0, 0, 0});
  in.att[3] = series({0, 0, 0});
  const Result r = buildTrajectory(c, in);
  ASSERT_TRUE(r.error.empty()) << r.error;
  EXPECT_EQ(r.skipped, 1u);
  EXPECT_EQ(r.samples.size(), 3u);  // the middle one is slerped from its neighbours
}

TEST(Trajectory, HeadingIsUnwrappedBeforeInterpolation) {
  Config c;
  c.attitude_kind = AttitudeKind::kHeading;
  c.angle_unit = AngleUnit::kDegree;
  Inputs in;
  in.pos[0] = series({0, 0, 0}, 0, kSec / 2);
  in.pos[1] = in.pos[0];
  in.pos[2] = in.pos[0];
  in.att[0] = series({350, 10});
  const Result r = buildTrajectory(c, in);
  ASSERT_TRUE(r.error.empty()) << r.error;
  ASSERT_EQ(r.timeline, Timeline::kPosition);
  ASSERT_EQ(r.samples.size(), 3u);
  // Midway between 350 and 10 deg is north, not south.
  expectNear(rotate(r.samples[1].orientation, {1, 0, 0}), {0, 1, 0});
}

TEST(Trajectory, RangeIsTheIntersectionWithoutExtrapolation) {
  Config c;
  c.attitude_kind = AttitudeKind::kHeading;
  Inputs in = positions({0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10}, std::vector<double>(11, 0), std::vector<double>(11, 0));
  in.att[0] = series({0, 0, 0}, 2 * kSec, 3 * kSec);  // 2 s .. 8 s
  const Result r = buildTrajectory(c, in);
  ASSERT_TRUE(r.error.empty()) << r.error;
  ASSERT_EQ(r.timeline, Timeline::kPosition);
  ASSERT_EQ(r.samples.size(), 7u);
  EXPECT_EQ(r.samples.front().ts_ns, 2 * kSec);
  EXPECT_EQ(r.samples.back().ts_ns, 8 * kSec);
}

TEST(Trajectory, AutoOriginIgnoresTheAttitudeRange) {
  const Inputs bare = positions({0, 1, 2, 3, 4, 5}, std::vector<double>(6, 0), std::vector<double>(6, 0));
  Config c;
  c.start_ns = 1 * kSec;
  const Result without_attitude = buildTrajectory(c, bare);

  c.attitude_kind = AttitudeKind::kHeading;
  Inputs late_heading = bare;
  late_heading.att[0] = series({0, 0}, 3 * kSec, kSec);  // starts after the position series
  const Result with_heading = buildTrajectory(c, late_heading);

  ASSERT_TRUE(without_attitude.error.empty()) << without_attitude.error;
  ASSERT_TRUE(with_heading.error.empty()) << with_heading.error;
  expectNear(without_attitude.anchor, {1, 0, 0});
  expectNear(with_heading.anchor, {1, 0, 0});
  EXPECT_EQ(with_heading.samples.front().ts_ns, 3 * kSec);
  expectNear(with_heading.samples.front().position, {0, 2, 0});  // 2 m north of the origin, in ENU
}

TEST(Trajectory, UserTimeRangeCrops) {
  Config c;
  c.start_ns = 3 * kSec;
  c.end_ns = 5 * kSec;
  const Result r =
      buildTrajectory(c, positions({0, 1, 2, 3, 4, 5, 6, 7}, std::vector<double>(8, 0), std::vector<double>(8, 0)));
  ASSERT_TRUE(r.error.empty()) << r.error;
  ASSERT_EQ(r.samples.size(), 3u);
  EXPECT_EQ(r.samples.front().ts_ns, 3 * kSec);
  expectNear(r.samples.front().position, {0, 0, 0});  // Auto origin: the first sample at or after start
}

TEST(Trajectory, StartAfterEndIsAnError) {
  Config c;
  c.start_ns = 5 * kSec;
  c.end_ns = 5 * kSec;
  EXPECT_FALSE(buildTrajectory(c, positions({0, 1}, {0, 0}, {0, 0})).error.empty());
}

TEST(Trajectory, DisjointRangesAreAnError) {
  Config c;
  c.attitude_kind = AttitudeKind::kHeading;
  Inputs in = positions({0, 1}, {0, 0}, {0, 0});
  in.att[0] = series({0, 0}, 10 * kSec);
  EXPECT_FALSE(buildTrajectory(c, in).error.empty());
}

TEST(Trajectory, DenserSourceSetsTheTimeline) {
  Config c;
  c.attitude_kind = AttitudeKind::kHeading;
  Inputs in = positions({0, 10}, {0, 0}, {0, 0});
  in.att[0] = series(std::vector<double>(11, 0), 0, kSec / 10);
  const Result r = buildTrajectory(c, in);
  ASSERT_TRUE(r.error.empty()) << r.error;
  EXPECT_EQ(r.timeline, Timeline::kAttitude);
  ASSERT_EQ(r.samples.size(), 11u);
  expectNear(r.samples[5].position, {0, 5, 0});  // position interpolated linearly

  c.timeline = Timeline::kPosition;
  EXPECT_EQ(buildTrajectory(c, in).samples.size(), 2u);
}

}  // namespace
