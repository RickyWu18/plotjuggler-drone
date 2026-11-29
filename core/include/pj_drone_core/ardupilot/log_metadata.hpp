// SPDX-License-Identifier: MIT

#pragma once

#include <map>
#include <string>
#include <string_view>

#include "pj_drone_core/ardupilot/vehicle.hpp"

namespace pj_drone::ardupilot {

/// What the ArduPilot logger metadata says about one field.
struct FieldMetadata {
  std::string description;
  std::string unit;  // e.g. "deg", "m/s"; empty when the metadata gives none
};

/// What the ArduPilot logger metadata says about one log message: its description and each of its fields.
struct MessageMetadata {
  std::string description;
  std::map<std::string, FieldMetadata> fields;  // field name (as the log names it) -> description and unit
};

/// The descriptions of the log messages of one ArduPilot build, from the upstream logger_metadata tool
/// (Tools/autotest/logger_metadata, published as LogMessages.json / LogMessages.xml).
struct LogMetadata {
  std::string git_sha;  // firmware commit the metadata was generated from; empty when the source does not say
  std::map<std::string, MessageMetadata> messages;  // message name -> description
};

/// The metadata built in for `vehicle` (Heli uses Copter's); null when there is none (Tracker, Blimp, AP_Periph,
/// unknown). Generated at build time from core/data/log_messages/<Vehicle>.json.xz by core/scripts/gen_log_messages.py.
/// The pointer stays valid for the life of the process.
const LogMetadata* builtinLogMetadata(VehicleType vehicle);

/// The entry of the message a sample group belongs to. `group_name` is what SampleSink::declareGroup receives: "ATT",
/// or "GPS/0" ("GPS/#0") for an instance of message GPS. Null when the metadata does not know the message. The
/// fields of the entry are looked up by the name the log gives them (FieldSpec::name), not by a display name.
const MessageMetadata* findMessageMetadata(const LogMetadata& metadata, std::string_view group_name);

}  // namespace pj_drone::ardupilot
