#pragma once

#include <cmath>
#include <numbers>

// Host-independent geometry for the trajectory creator. Units: metres, radians. Quaternions are Hamilton, stored
// (x, y, z, w) like PlotJuggler's FrameTransform.

namespace pj_drone::trajectory {

struct Vec3 {
  double x = 0;
  double y = 0;
  double z = 0;

  bool operator==(const Vec3&) const = default;
};

inline Vec3 operator+(const Vec3& a, const Vec3& b) {
  return {a.x + b.x, a.y + b.y, a.z + b.z};
}

inline Vec3 operator-(const Vec3& a, const Vec3& b) {
  return {a.x - b.x, a.y - b.y, a.z - b.z};
}

inline Vec3 operator*(double k, const Vec3& v) {
  return {k * v.x, k * v.y, k * v.z};
}

struct Quat {
  double x = 0;
  double y = 0;
  double z = 0;
  double w = 1;
};

inline Quat operator*(const Quat& a, const Quat& b) {
  return {
      a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
      a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
      a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
      a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
  };
}

/// False when q cannot be normalised (zero length or non-finite).
inline bool normalize(Quat& q) {
  const double n = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (!std::isfinite(n) || n < 1e-12) {
    return false;
  }
  q = {q.x / n, q.y / n, q.z / n, q.w / n};
  return true;
}

/// R = Rz(yaw) * Ry(pitch) * Rx(roll), the 3-2-1 sequence.
inline Quat quatFromEuler321(double roll, double pitch, double yaw) {
  const double cr = std::cos(roll / 2), sr = std::sin(roll / 2);
  const double cp = std::cos(pitch / 2), sp = std::sin(pitch / 2);
  const double cy = std::cos(yaw / 2), sy = std::sin(yaw / 2);
  return {
      sr * cp * cy - cr * sp * sy,
      cr * sp * cy + sr * cp * sy,
      cr * cp * sy - sr * sp * cy,
      cr * cp * cy + sr * sp * sy,
  };
}

/// Shortest-arc spherical interpolation, t in [0, 1]. Inputs must be unit length.
inline Quat slerp(const Quat& a, Quat b, double t) {
  double dot = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
  if (dot < 0) {
    b = {-b.x, -b.y, -b.z, -b.w};
    dot = -dot;
  }
  double wa = 1.0 - t;
  double wb = t;
  if (dot < 0.9995) {
    const double theta = std::acos(dot);
    const double s = std::sin(theta);
    wa = std::sin((1.0 - t) * theta) / s;
    wb = std::sin(t * theta) / s;
  }
  Quat q{wa * a.x + wb * b.x, wa * a.y + wb * b.y, wa * a.z + wb * b.z, wa * a.w + wb * b.w};
  normalize(q);
  return q;
}

/// C: NED -> ENU. C is its own inverse, so it also maps ENU -> NED.
inline Vec3 swapNedEnu(const Vec3& v) {
  return {v.y, v.x, -v.z};
}

/// C as a rotation: 180 deg about (1, 1, 0) / sqrt(2).
inline constexpr Quat kQuatEnuFromNed{std::numbers::sqrt2 / 2.0, std::numbers::sqrt2 / 2.0, 0, 0};

/// B for an FLU vehicle frame, diag(1, -1, -1): 180 deg about x.
inline constexpr Quat kQuatFrdFromFlu{1, 0, 0, 0};

struct Geodetic {
  double lat_deg = 0;
  double lon_deg = 0;
  double alt_m = 0;
};

/// WGS84 position -> metres north/east/down of `origin`, through ECEF (exact at any range).
Vec3 geodeticToNed(const Geodetic& point, const Geodetic& origin);

}  // namespace pj_drone::trajectory
