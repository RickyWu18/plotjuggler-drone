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
enum class LengthUnit { kMillimetre, kCentimetre, kMetre, kFoot };
enum class AttitudeKind { kNone, kHeading, kRpy, kQuaternion };
enum class AngleUnit { kRadian, kDegree };
enum class QuatOrder { kWxyz, kXyzw };
enum class OriginMode { kNone, kAuto, kCustom };
enum class VehicleFrame { kFrd, kFlu };
/// Which source's timestamps the output samples use.
enum class Timeline { kPosition, kAttitude };

struct Config {
  PositionKind position_kind = PositionKind::kCartesian;
  WorldAxes axes = WorldAxes::kNed;             // Cartesian only
  LengthUnit length_unit = LengthUnit::kMetre;  // Cartesian only
  AttitudeKind attitude_kind = AttitudeKind::kNone;
  AngleUnit angle_unit = AngleUnit::kRadian;
  QuatOrder quat_order = QuatOrder::kWxyz;
  /// How a new world's anchor is chosen; ignored when `anchor` is set.
  OriginMode origin_mode = OriginMode::kAuto;
  /// Input layer: x/y/z in `axes` and `length_unit`, or latitude/longitude (deg) and altitude (m).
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
