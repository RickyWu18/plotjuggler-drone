// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/collectors/vehicle_collector.hpp"

namespace pj_drone::ardupilot_new {

namespace {

struct FirmwarePrefix {
  std::string_view prefix;
  VehicleType type;
};

// "ArduRover", not "Rover". Heli firmware reports "ArduCopter"; AP_Periph's prefix was not verified.
constexpr FirmwarePrefix kFirmwarePrefixes[] = {
    {"ArduCopter", VehicleType::kCopter}, {"ArduPlane", VehicleType::kPlane}, {"AntennaTracker", VehicleType::kTracker},
    {"ArduSub", VehicleType::kSub},       {"Blimp", VehicleType::kBlimp},     {"ArduRover", VehicleType::kRover},
};

// VER.BU -> vehicle (AP_Vehicle_Type.h). kUnknown for values that are not in the table.
VehicleType vehicleFromBuildId(int build_id) {
  switch (build_id) {
    case 1:
      return VehicleType::kRover;
    case 2:
      return VehicleType::kCopter;
    case 3:
      return VehicleType::kPlane;
    case 4:
      return VehicleType::kTracker;
    case 7:
      return VehicleType::kSub;
    case 9:
      return VehicleType::kPeriph;
    case 12:
      return VehicleType::kBlimp;
    case 13:
      return VehicleType::kHeli;
    default:
      return VehicleType::kUnknown;
  }
}

// Vehicle named by a firmware string such as "ArduCopter V4.8.0-dev (abc)". Text inside the last "[...]" replaces the
// string first (custom firmware writes "custom name [original name]"); `custom` reports whether that happened.
// kUnknown when the prefix is not a known firmware name.
VehicleType vehicleFromFirmwareString(std::string_view firmware, bool* custom = nullptr) {
  if (custom != nullptr) {
    *custom = false;
  }
  const size_t open = firmware.rfind('[');
  if (open != std::string_view::npos) {
    const size_t close = firmware.find(']', open);
    if (close != std::string_view::npos) {
      firmware = firmware.substr(open + 1, close - open - 1);
      if (custom != nullptr) {
        *custom = true;
      }
    }
  }
  for (const FirmwarePrefix& entry : kFirmwarePrefixes) {
    if (firmware.substr(0, entry.prefix.size()) == entry.prefix) {
      return entry.type;
    }
  }
  return VehicleType::kUnknown;
}

}  // namespace

VehicleType vehicleFamily(VehicleType type) {
  return type == VehicleType::kHeli ? VehicleType::kCopter : type;
}

const char* vehicleName(VehicleType type) {
  switch (type) {
    case VehicleType::kRover:
      return "Rover";
    case VehicleType::kCopter:
      return "Copter";
    case VehicleType::kPlane:
      return "Plane";
    case VehicleType::kTracker:
      return "Tracker";
    case VehicleType::kSub:
      return "Sub";
    case VehicleType::kPeriph:
      return "AP_Periph";
    case VehicleType::kBlimp:
      return "Blimp";
    case VehicleType::kHeli:
      return "Heli";
    case VehicleType::kUnknown:
      break;
  }
  return "Unknown";
}

Action VehicleCollector::onRow(const RowView& row) {
  if (build_.bound(row)) {
    const std::optional<uint8_t> build = build_.read(row);
    if (build && !build_id_) {
      build_id_ = *build;
    }
    const std::optional<std::string_view> firmware = firmware_.read(row);
    if (firmware && ver_firmware_.empty()) {
      ver_firmware_ = std::string(*firmware);
    }
    return Action::kContinue;
  }
  const std::string_view text = text_.read(row);
  if (msg_firmware_.empty() && vehicleFromFirmwareString(text) != VehicleType::kUnknown) {
    msg_firmware_ = std::string(text);
  }
  return Action::kContinue;
}

VehicleInfo VehicleCollector::info() const {
  VehicleInfo info;
  info.build_id = build_id_;
  if (build_id_) {
    info.from_build_id = vehicleFromBuildId(*build_id_);
  }

  // The firmware-string result: VER.FWS first, the MSG copy only when VER gives nothing usable.
  VehicleSource fw_source = VehicleSource::kNone;
  if (!ver_firmware_.empty()) {
    info.from_firmware = vehicleFromFirmwareString(ver_firmware_, &info.custom);
    info.firmware = ver_firmware_;
    fw_source = VehicleSource::kVerFirmware;
  }
  if (info.from_firmware == VehicleType::kUnknown && !msg_firmware_.empty()) {
    info.from_firmware = vehicleFromFirmwareString(msg_firmware_, &info.custom);
    info.firmware = msg_firmware_;
    fw_source = VehicleSource::kMsgFirmware;
  }

  const bool have_build = info.from_build_id != VehicleType::kUnknown;
  const bool have_fw = info.from_firmware != VehicleType::kUnknown;
  if (have_build && have_fw && vehicleFamily(info.from_build_id) != vehicleFamily(info.from_firmware)) {
    info.conflict = true;  // report both, pick neither
  } else if (have_build) {
    info.type = info.from_build_id;
    info.source = VehicleSource::kVerBuildId;
  } else if (have_fw) {
    info.type = info.from_firmware;
    info.source = fw_source;
  }
  return info;
}

}  // namespace pj_drone::ardupilot_new
