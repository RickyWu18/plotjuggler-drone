// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "pj_drone_core/ardupilot_new/walk/collector.hpp"
#include "pj_drone_core/ardupilot_new/walk/field_binding.hpp"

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

const char* vehicleName(VehicleType type);

/// kHeli counts as kCopter (same firmware name, same flight modes); every other type is its own family.
VehicleType vehicleFamily(VehicleType type);

/// VER and MSG: the vehicle the log comes from, by the rules of docs/ardupilot/log_vehicle_type.md section 6.
///
/// The first VER of the log gives the build id and the firmware string (a later one, of a log with several boots
/// joined, changes nothing); the first MSG naming a firmware is the fallback. The build id wins; else the firmware
/// string of VER, else that of MSG. When the build id and the firmware string name different vehicles, neither is
/// picked.
class VehicleCollector final : public Collector {
 public:
  bool wants(const MessageLayout& layout) override {
    return bindAll(layout, build_, firmware_) || bindAll(layout, text_);
  }
  Action onRow(const RowView& row) override;

  VehicleInfo info() const;

 private:
  FieldBinding<std::optional<uint8_t>> build_{"VER.BU"};
  FieldBinding<std::optional<std::string_view>> firmware_{"VER.FWS"};
  FieldBinding<std::string_view> text_{"MSG.Message"};

  std::optional<int> build_id_;
  std::string ver_firmware_;
  std::string msg_firmware_;
};

}  // namespace pj_drone::ardupilot_new
