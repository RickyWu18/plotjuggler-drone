// SPDX-License-Identifier: MIT

#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

#include "pj_drone_core/ardupilot/walk/collector.hpp"
#include "pj_drone_core/ardupilot/walk/field_binding.hpp"

namespace pj_drone::ardupilot {

enum class VehicleType { kUnknown, kRover, kCopter, kPlane, kTracker, kSub, kPeriph, kBlimp, kHeli };

// Most trusted first.
enum class VehicleSource { kNone, kVerBuildId, kVerFirmware, kMsgFirmware };

struct VehicleInfo {
  VehicleType type = VehicleType::kUnknown;
  VehicleSource source = VehicleSource::kNone;
  bool conflict = false;  // sources disagree, so neither is picked
  bool custom = false;
  std::optional<int> build_id;
  VehicleType from_build_id = VehicleType::kUnknown;
  VehicleType from_firmware = VehicleType::kUnknown;
  std::string firmware;
};

const char* vehicleName(VehicleType type);

// Heli shares Copter's firmware name and flight modes.
VehicleType vehicleFamily(VehicleType type);

// Rules: docs/ardupilot/log_vehicle_type.md section 6. Only the first VER counts: joined multi-boot logs repeat it.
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

}  // namespace pj_drone::ardupilot
