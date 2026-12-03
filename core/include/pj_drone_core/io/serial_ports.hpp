// SPDX-License-Identifier: MIT

#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace pj_drone::io {

struct SerialPortInfo {
  std::string name;             // short name shown to the user, e.g. "COM3" or "ttyUSB0"
  std::string system_location;  // what to open, e.g. "\\\\.\\COM3" or "/dev/ttyUSB0"
};

/// Serial ports currently present on the machine, sorted by name.
std::vector<SerialPortInfo> availableSerialPorts();

/// The port currently present under its short `name`, or nullopt when it is not plugged in.
std::optional<SerialPortInfo> findSerialPort(std::string_view name);

}  // namespace pj_drone::io
