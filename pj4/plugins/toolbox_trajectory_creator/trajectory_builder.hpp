#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "trajectory_math.hpp"

// Turns scalar series into a time-ordered list of poses for the 3D scene. Three layers: the input layer (how the
// user's series are read), the internal layer (NED position, attitude as R_NED<-FRD) and the output layer (world ENU,
// vehicle FRD or FLU). Pure C++: no SDK types, so it is unit-tested without a host.

namespace pj_drone::trajectory {

/// One scalar series. Nulls and non-finite values must already be dropped; timestamps are nanoseconds and
/// non-decreasing.
struct Series {
  std::vector<int64_t> t;
  std::vector<double> v;
};

enum class PositionKind { kCartesian, kWgs84 };
enum class WorldAxes { kNed, kEnu };
/// Each unit enum ends with kCustom: the factor then comes from the matching `*_scale` of Config.
enum class LengthUnit { kMillimetre, kCentimetre, kMetre, kFoot, kCustom };
enum class AttitudeKind { kNone, kHeading, kRpy, kQuaternion };
enum class AngleUnit { kRadian, kDegree, kCustom };
/// Unit of WGS84 latitude and longitude.
enum class GeoUnit { kDegree, kDegE7, kRadian, kCustom };
enum class QuatOrder { kWxyz, kXyzw };
enum class OriginMode { kNone, kAuto, kCustom };
enum class VehicleFrame { kFrd, kFlu };
/// Which source's timestamps the output samples use.
enum class Timeline { kPosition, kAttitude };

/// What one input unit is worth: metres, radians or degrees. kCustom has no preset and returns 1.
double presetScale(LengthUnit unit);
double presetScale(AngleUnit unit);
double presetScale(GeoUnit unit);

struct Config {
  PositionKind position_kind = PositionKind::kCartesian;
  WorldAxes axes = WorldAxes::kNed;  // Cartesian only
  /// Cartesian x/y/z, and the altitude of WGS84 input.
  LengthUnit length_unit = LengthUnit::kMetre;
  GeoUnit geo_unit = GeoUnit::kDegree;  // WGS84 latitude and longitude only
  AttitudeKind attitude_kind = AttitudeKind::kNone;
  AngleUnit angle_unit = AngleUnit::kRadian;
  /// Used only under kCustom: metres, radians and degrees per input unit. Must be finite and not zero.
  double length_scale = 1.0;
  double angle_scale = 1.0;
  double geo_scale = 1.0;
  QuatOrder quat_order = QuatOrder::kWxyz;
  /// How a new world's anchor is chosen; ignored when `anchor` is set.
  OriginMode origin_mode = OriginMode::kAuto;
  /// Cartesian: x/y/z in `axes` and `length_unit`. WGS84: latitude and longitude in degrees and altitude in metres,
  /// whatever the input units.
  Vec3 custom_origin;
  /// The anchor of an existing world, in the form of Result::anchor.
  std::optional<Vec3> anchor;
  VehicleFrame vehicle_frame = VehicleFrame::kFrd;
  std::optional<int64_t> start_ns;
  std::optional<int64_t> end_ns;
  /// Default: the source with more samples in the time range.
  std::optional<Timeline> timeline;
};

/// pos: x/y/z or latitude/longitude/altitude. att: heading; roll/pitch/yaw; or the four quaternion components in
/// `quat_order`. Within each group the first series sets that group's timestamps.
struct Inputs {
  Series pos[3];
  Series att[4];
};

/// Output layer: position in the world frame (ENU, metres), orientation R_ENU<-vehicle.
struct Sample {
  int64_t ts_ns = 0;
  Vec3 position;
  Quat orientation;
};

struct Result {
  std::vector<Sample> samples;
  size_t skipped = 0;  // attitude samples dropped: zero-length or non-finite quaternion
  /// The world anchor used: NED metres for Cartesian input, latitude/longitude (deg) and altitude (m) for WGS84. The
  /// form does not depend on the input axes or unit, so trajectories with different ones can share it.
  Vec3 anchor;
  Timeline timeline = Timeline::kPosition;
  std::string error;  // non-empty: nothing was produced
};

size_t attitudeSeriesCount(AttitudeKind kind);

Result buildTrajectory(const Config& config, const Inputs& inputs);

}  // namespace pj_drone::trajectory
