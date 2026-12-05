#pragma once

#include <cstdint>
#include <pj_base/builtin/scene_entities.hpp>
#include <string>

#include "trajectory_builder.hpp"

// A vehicle drawn from scene primitives, attached to the trajectory's vehicle frame so the 3D scene moves it with the
// TF. No asset file: the shapes are generated here.

namespace pj_drone::trajectory {

enum class VehicleModel { kNone, kQuadcopter, kFixedWing };

/// The size, in metres, the panel offers for `kind`: 5 for a quadcopter, 10 for a fixed-wing (and for kNone, 5).
double defaultModelSize(VehicleModel kind);

/// The model of `kind` (not kNone), `size_m` across: the motor-to-motor diagonal of a quadcopter, the wingspan of a
/// fixed-wing. Its shapes are placed in the vehicle axes `frame`, forward along +x, so it points where the TF does.
/// The entity is locked to `frame_id`, stamped `ts_ns` and never expires.
PJ::sdk::SceneEntity vehicleEntity(
    VehicleModel kind, double size_m, VehicleFrame frame, const std::string& frame_id, int64_t ts_ns);

}  // namespace pj_drone::trajectory
