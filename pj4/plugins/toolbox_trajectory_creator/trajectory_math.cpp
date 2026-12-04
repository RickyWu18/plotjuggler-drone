#include "trajectory_math.hpp"

namespace pj_drone::trajectory {
namespace {

constexpr double kWgs84A = 6378137.0;
constexpr double kWgs84E2 = 6.69437999014e-3;
constexpr double kDegToRad = std::numbers::pi / 180.0;

Vec3 geodeticToEcef(const Geodetic& g) {
  const double lat = g.lat_deg * kDegToRad;
  const double lon = g.lon_deg * kDegToRad;
  const double sin_lat = std::sin(lat);
  const double n = kWgs84A / std::sqrt(1.0 - kWgs84E2 * sin_lat * sin_lat);
  return {
      (n + g.alt_m) * std::cos(lat) * std::cos(lon),
      (n + g.alt_m) * std::cos(lat) * std::sin(lon),
      (n * (1.0 - kWgs84E2) + g.alt_m) * sin_lat,
  };
}

}  // namespace

Vec3 geodeticToNed(const Geodetic& point, const Geodetic& origin) {
  const Vec3 d = geodeticToEcef(point) - geodeticToEcef(origin);
  const double lat = origin.lat_deg * kDegToRad;
  const double lon = origin.lon_deg * kDegToRad;
  const double sin_lat = std::sin(lat), cos_lat = std::cos(lat);
  const double sin_lon = std::sin(lon), cos_lon = std::cos(lon);
  return {
      -sin_lat * cos_lon * d.x - sin_lat * sin_lon * d.y + cos_lat * d.z,
      -sin_lon * d.x + cos_lon * d.y,
      -cos_lat * cos_lon * d.x - cos_lat * sin_lon * d.y - sin_lat * d.z,
  };
}

}  // namespace pj_drone::trajectory
