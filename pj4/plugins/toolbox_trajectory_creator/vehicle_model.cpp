#include "vehicle_model.hpp"

#include <cmath>
#include <numbers>

namespace pj_drone::trajectory {
namespace {

using PJ::sdk::ColorRGBA;
using PJ::sdk::Pose;
using PJ::sdk::Vector3;

constexpr ColorRGBA kBody{70, 70, 75, 255};
constexpr ColorRGBA kArm{40, 40, 45, 255};
// Navigation-light convention: left (port) red, right (starboard) green. Rotor discs stay translucent.
constexpr ColorRGBA kLeftRotor{230, 50, 45, 170};
constexpr ColorRGBA kRightRotor{40, 190, 70, 170};
constexpr ColorRGBA kLeftWing{230, 50, 45, 255};
constexpr ColorRGBA kRightWing{40, 190, 70, 255};
constexpr ColorRGBA kTail{225, 225, 230, 255};

Quat aboutZ(double angle) {
  return {0, 0, std::sin(angle / 2), std::cos(angle / 2)};
}

Quat aboutY(double angle) {
  return {0, std::sin(angle / 2), 0, std::cos(angle / 2)};
}

/// Writes shapes authored in FLU (x forward, y left, z up), in metres, into the entity's vehicle axes.
class Shapes {
 public:
  Shapes(PJ::sdk::SceneEntity& entity, VehicleFrame frame) : entity_(entity), frd_(frame == VehicleFrame::kFrd) {}

  void cube(const Vec3& centre, const Vec3& size, const ColorRGBA& color, const Quat& q = {}) {
    PJ::sdk::CubePrimitive& c = entity_.cubes.emplace_back();
    c.pose = place(centre, q);
    c.size = {size.x, size.y, size.z};
    c.color = color;
  }

  /// A cylinder whose axis is local z; `top_scale` 0 makes a cone pointing to +z.
  void cylinder(
      const Vec3& centre, double diameter, double height, const ColorRGBA& color, const Quat& q = {},
      double top_scale = 1.0) {
    PJ::sdk::CylinderPrimitive& c = entity_.cylinders.emplace_back();
    c.pose = place(centre, q);
    c.size = {diameter, diameter, height};
    c.top_scale = top_scale;
    c.color = color;
  }

 private:
  /// FRD = R_x(180 deg) * FLU: y and z change sign.
  Pose place(const Vec3& p, const Quat& q) const {
    const Vec3 at = frd_ ? Vec3{p.x, -p.y, -p.z} : p;
    const Quat r = frd_ ? kQuatFrdFromFlu * q : q;
    return {Vector3{at.x, at.y, at.z}, PJ::sdk::Quaternion{r.x, r.y, r.z, r.w}};
  }

  PJ::sdk::SceneEntity& entity_;
  bool frd_;
};

/// X layout: two crossed arms, motors on the diagonals; left rotors red, right green (+y is left in FLU).
void quadcopter(Shapes& shapes, double s) {
  constexpr double kPi = std::numbers::pi;
  shapes.cube({0, 0, 0}, {0.22 * s, 0.22 * s, 0.07 * s}, kBody);
  for (const double angle : {kPi / 4, -kPi / 4}) {
    shapes.cube({0, 0, 0}, {s, 0.035 * s, 0.025 * s}, kArm, aboutZ(angle));
  }
  const double arm = s / 2;
  for (const double angle : {kPi / 4, -kPi / 4, 3 * kPi / 4, -3 * kPi / 4}) {
    const Vec3 motor{arm * std::cos(angle), arm * std::sin(angle), 0};
    shapes.cylinder(motor + Vec3{0, 0, 0.025 * s}, 0.07 * s, 0.05 * s, kArm);
    shapes.cylinder(motor + Vec3{0, 0, 0.055 * s}, 0.42 * s, 0.008 * s, std::sin(angle) > 0 ? kLeftRotor : kRightRotor);
  }
}

/// Fuselage along x with a nose cone, high wing (left half red, right half green), conventional tail.
void fixedWing(Shapes& shapes, double s) {
  const Quat along_x = aboutY(std::numbers::pi / 2);  // local z -> +x
  shapes.cylinder({-0.05 * s, 0, 0}, 0.08 * s, 0.7 * s, kBody, along_x);
  shapes.cylinder({0.35 * s, 0, 0}, 0.08 * s, 0.1 * s, kBody, along_x, 0.0);
  const Vec3 half_wing{0.16 * s, 0.5 * s, 0.015 * s};
  shapes.cube({0.08 * s, 0.25 * s, 0.03 * s}, half_wing, kLeftWing);
  shapes.cube({0.08 * s, -0.25 * s, 0.03 * s}, half_wing, kRightWing);
  shapes.cube({-0.36 * s, 0, 0}, {0.1 * s, 0.34 * s, 0.012 * s}, kTail);
  shapes.cube({-0.36 * s, 0, 0.08 * s}, {0.11 * s, 0.012 * s, 0.14 * s}, kTail);
}

}  // namespace

double defaultModelSize(VehicleModel kind) {
  return kind == VehicleModel::kFixedWing ? 10.0 : 5.0;
}

PJ::sdk::SceneEntity vehicleEntity(
    VehicleModel kind, double size_m, VehicleFrame frame, const std::string& frame_id, int64_t ts_ns) {
  PJ::sdk::SceneEntity entity;
  entity.timestamp_ns = ts_ns;
  entity.frame_id = frame_id;
  entity.id = frame_id;
  entity.frame_locked = true;
  Shapes shapes(entity, frame);
  switch (kind) {
    case VehicleModel::kQuadcopter:
      quadcopter(shapes, size_m);
      break;
    case VehicleModel::kFixedWing:
      fixedWing(shapes, size_m);
      break;
    case VehicleModel::kNone:
      break;
  }
  return entity;
}

}  // namespace pj_drone::trajectory
