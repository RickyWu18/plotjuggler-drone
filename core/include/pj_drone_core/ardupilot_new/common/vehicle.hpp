// SPDX-License-Identifier: MIT

#pragma once

#include <optional>
#include <string>
#include <string_view>

namespace pj_drone::ardupilot_new {

/// Vehicle kinds a log can come from. kHeli shares ArduCopter's firmware name and flight modes.
enum class VehicleType { kUnknown, kRover, kCopter, kPlane, kTracker, kSub, kPeriph, kBlimp, kHeli };

/// Where VehicleInfo::type came from, most trusted first. See docs/ardupilot/log_vehicle_type.md.
enum class VehicleSource { kNone, kVerBuildId, kVerFirmware, kMsgFirmware };

struct VehicleInfo {
  VehicleType type = VehicleType::kUnknown;  // kUnknown also when the sources disagree (see `conflict`)
  VehicleSource source = VehicleSource::kNone;
  bool conflict = false;  // VER.BU and the firmware string name different vehicles: neither is picked
  bool custom = false;    // the firmware string was "custom [original]"
  std::optional<int> build_id;
  VehicleType from_build_id = VehicleType::kUnknown;
  VehicleType from_firmware = VehicleType::kUnknown;
  std::string firmware;  // the string the firmware-based result came from; empty when there is none
};

/// VER.BU -> vehicle (AP_Vehicle_Type.h). kUnknown for values that are not in the table.
VehicleType vehicleFromBuildId(int build_id);

/// Vehicle named by a firmware string such as "ArduCopter V4.8.0-dev (abc)". Text inside the last "[...]" replaces the
/// string first (custom firmware writes "custom name [original name]"); `custom` reports whether that happened.
/// kUnknown when the prefix is not a known firmware name.
VehicleType vehicleFromFirmwareString(std::string_view firmware, bool* custom = nullptr);

const char* vehicleName(VehicleType type);

/// kHeli counts as kCopter (same firmware name, same flight modes); every other type is its own family.
VehicleType vehicleFamily(VehicleType type);

/// Collects the vehicle evidence of a log (VER.BU, VER.FWS, MSG text) and applies the rules of
/// docs/ardupilot/log_vehicle_type.md section 6.
class VehicleDetector {
 public:
  /// The first VER of a log wins: a later one (a log with several boots joined) does not change the vehicle.
  void setBuildId(int build_id);
  void setVerFirmware(std::string_view firmware);
  /// Offer a MSG text; only the first one naming a firmware is used.
  void offerMessage(std::string_view text);

  VehicleInfo info() const;

 private:
  std::optional<int> build_id_;
  std::string ver_firmware_;
  std::string msg_firmware_;
};

}  // namespace pj_drone::ardupilot_new
