// SPDX-License-Identifier: MIT

#pragma once

#include <algorithm>
#include <array>
#include <bitset>
#include <cstring>
#include <map>
#include <string>
#include <unordered_map>
#include <utility>

#include "pj_drone_core/ardupilot_new/common/gps_time.hpp"
#include "pj_drone_core/ardupilot_new/common/le.hpp"
#include "pj_drone_core/ardupilot_new/common/log_info.hpp"

namespace pj_drone::ardupilot_new::detail {

// The visitor of the one walk that builds a LogInfo (see prescan()). extract() runs the same visitor with collectors on
// the side, so a walk that gathers selected data learns the log's schemas, instances, GPS offset and vehicle too.

constexpr uint8_t kGpsFixed3D = 3;  // GPS_OK_FIX_3D
constexpr uint32_t kMsPerWeek = 604800000;

/// Which message a row belongs to, for the few messages the prescan reads beyond the schema.
enum class Special : uint8_t { kNone, kVer, kMsg, kGps };

/// What the prescan keeps for one message id beside its published schema.
struct MessageState {
  Special special = Special::kNone;
  bool resolved = false;  // the instance column was chosen (at the first data row)
  std::bitset<256> instances;

  // Field indices of the columns read by role; -1 when the message lacks them.
  int unit_id = -1, unit_label = -1;                     // UNIT.Id, UNIT.Label
  int mult_id = -1, mult_value = -1;                     // MULT.Id, MULT.Mult
  int fmtu_type = -1, fmtu_units = -1, fmtu_mults = -1;  // FMTU.FmtType, UnitIds, MultIds
  int ver_build = -1, ver_firmware = -1;                 // VER.BU, VER.FWS
  int msg_text = -1;                                     // MSG.Message
  int gps_status = -1, gps_ms = -1, gps_week = -1;       // GPS.Status, GMS, GWk
};

struct PendingFmtu {
  char units[16] = {};
  char mults[16] = {};
};

class Prescanner {
 public:
  Prescanner() {
    // Seed the built-in multiplier ids so scaling works without MULT rows.
    mult_table_ = {{'?', 1.0},  {'-', 1.0},  {'0', 1.0},  {'A', 1e-1}, {'B', 1e-2},
                   {'C', 1e-3}, {'D', 1e-4}, {'E', 1e-5}, {'F', 1e-6}, {'G', 1e-7},
                   {'I', 1e-9}, {'1', 1e1},  {'2', 1e2},  {'!', 3.6},  {'/', 3600.0}};
  }

  /// Returns true when the definition is new: the walker then frames packets of that id with its length.
  bool onFmt(const uint8_t* payload) {
    MessageSchema schema = schemaFromFmt(payload);
    const int16_t existing = info_.index_by_id[schema.id];
    if (existing >= 0) {
      if (!info_.messages[static_cast<size_t>(existing)].sameDefinition(schema)) {
        info_.fmt_conflicts++;
      }
      return false;
    }

    const uint8_t id = schema.id;
    info_.index_by_id[id] = static_cast<int16_t>(info_.messages.size());
    info_.messages.push_back(std::move(schema));
    bindRoles(info_.messages.back(), state_[id]);

    if (pending_valid_[id]) {
      applyFmtu(info_.messages.back(), pending_[id].units, pending_[id].mults);
      pending_valid_[id] = false;
    }
    return true;
  }

  bool onPacket(uint8_t id, const uint8_t* payload, size_t payload_len) {
    MessageSchema& message = info_.messages[static_cast<size_t>(info_.index_by_id[id])];
    // A definition whose fields do not fit its own declared length is corrupt: reading it would run past the packet.
    if (message.payload_size > payload_len) {
      return true;
    }
    MessageState& state = state_[id];
    info_.packet_count++;
    message.count++;

    switch (message.role) {
      case MessageRole::kUnit:
        readUnit(message, state, payload);
        break;
      case MessageRole::kMult:
        readMult(message, state, payload);
        break;
      case MessageRole::kFmtu:
        readFmtu(message, state, payload);
        break;
      case MessageRole::kFile:
        break;
      case MessageRole::kData:
        readData(message, state, payload);
        break;
    }
    return true;
  }

  /// The schema of a message the walk has read the FMT row of; null before that.
  const MessageSchema* schema(uint8_t id) const {
    return info_.find(id);
  }

  LogInfo finish(Status status, uint64_t skipped_bytes) {
    for (MessageSchema& message : info_.messages) {
      finalizeSchema(message, state_[message.id]);
    }
    info_.vehicle = detector_.info();
    info_.status = status;
    info_.skipped_bytes = skipped_bytes;
    return std::move(info_);
  }

 private:
  /// Decides, from the message name, how the prescan reads it, and finds the columns it needs.
  static void bindRoles(MessageSchema& message, MessageState& state) {
    const std::string& name = message.name;
    if (name == "UNIT") {
      message.role = MessageRole::kUnit;
      state.unit_id = message.findField("Id", formatIsByte);
      state.unit_label = message.findField("Label", formatIsString);
    } else if (name == "MULT") {
      message.role = MessageRole::kMult;
      state.mult_id = message.findField("Id", formatIsByte);
      state.mult_value = message.findField("Mult", ValueType::kFloat64);
    } else if (name == "FMTU") {
      message.role = MessageRole::kFmtu;
      state.fmtu_type = message.findField("FmtType", formatIsByte);
      if (state.fmtu_type < 0) {
        state.fmtu_type = message.findField("FmtType", ValueType::kUint16);
      }
      state.fmtu_units = message.findField("UnitIds", formatIsString);
      state.fmtu_mults = message.findField("MultIds", formatIsString);
    } else if (name == "FILE") {
      message.role = MessageRole::kFile;
    } else if (name == "VER") {
      state.special = Special::kVer;
      state.ver_build = message.findField("BU", formatIsUnsignedByte);
      state.ver_firmware = message.findField("FWS", formatIsString);
    } else if (name == "MSG") {
      state.special = Special::kMsg;
      state.msg_text = message.findField("Message", formatIsString);
    } else if (name == "GPS") {
      state.special = Special::kGps;
      state.gps_status = message.findField("Status", formatIsUnsignedByte);
      state.gps_ms = message.findField("GMS", ValueType::kUint32);
      state.gps_week = message.findField("GWk", ValueType::kUint16);
    }
  }

  static void applyFmtu(MessageSchema& message, const char* units, const char* mults) {
    const size_t n = std::min(message.fields.size(), size_t{16});
    for (size_t i = 0; i < n; i++) {
      if (units[i] != '\0') {
        message.fields[i].unit_id = units[i];
      }
      if (mults[i] != '\0') {
        message.fields[i].mult_id = mults[i];
      }
    }
  }

  void readUnit(const MessageSchema& message, const MessageState& state, const uint8_t* payload) {
    if (state.unit_id < 0 || state.unit_label < 0) {
      return;
    }
    const FieldSchema& id_field = message.fields[static_cast<size_t>(state.unit_id)];
    const FieldSchema& label_field = message.fields[static_cast<size_t>(state.unit_label)];
    const char id = static_cast<char>(readLe<int8_t>(payload + id_field.offset));
    if (id != 0) {
      unit_table_[id] = std::string(readText(payload + label_field.offset, label_field.size));
    }
  }

  void readMult(const MessageSchema& message, const MessageState& state, const uint8_t* payload) {
    if (state.mult_id < 0 || state.mult_value < 0) {
      return;
    }
    const FieldSchema& id_field = message.fields[static_cast<size_t>(state.mult_id)];
    const FieldSchema& value_field = message.fields[static_cast<size_t>(state.mult_value)];
    const char id = static_cast<char>(readLe<int8_t>(payload + id_field.offset));
    if (id != 0) {
      mult_table_[id] = readLe<double>(payload + value_field.offset);
    }
  }

  void readFmtu(const MessageSchema& message, const MessageState& state, const uint8_t* payload) {
    if (state.fmtu_type < 0 || state.fmtu_units < 0 || state.fmtu_mults < 0) {
      return;
    }
    const FieldSchema& type_field = message.fields[static_cast<size_t>(state.fmtu_type)];
    const FieldSchema& units_field = message.fields[static_cast<size_t>(state.fmtu_units)];
    const FieldSchema& mults_field = message.fields[static_cast<size_t>(state.fmtu_mults)];

    const uint8_t type = type_field.size == 2 ? static_cast<uint8_t>(readLe<uint16_t>(payload + type_field.offset))
                                              : payload[type_field.offset];
    char units[16] = {};
    char mults[16] = {};
    std::memcpy(units, payload + units_field.offset, std::min<size_t>(units_field.size, sizeof(units)));
    std::memcpy(mults, payload + mults_field.offset, std::min<size_t>(mults_field.size, sizeof(mults)));

    const int16_t index = info_.index_by_id[type];
    if (index >= 0) {
      applyFmtu(info_.messages[static_cast<size_t>(index)], units, mults);
    } else {
      // The FMT row of this type has not come yet.
      std::memcpy(pending_[type].units, units, sizeof(units));
      std::memcpy(pending_[type].mults, mults, sizeof(mults));
      pending_valid_[type] = true;
    }
  }

  void readData(MessageSchema& message, MessageState& state, const uint8_t* payload) {
    // The instance column is chosen once, at the message's first row, from the units FMTU has given by then.
    if (!state.resolved) {
      state.resolved = true;
      message.chooseInstanceField();
    }

    if (message.time_field >= 0) {
      const uint64_t time_us =
          readLe<uint64_t>(payload + message.fields[static_cast<size_t>(message.time_field)].offset);
      const int64_t time_ns = static_cast<int64_t>(time_us * 1000U);
      if (message.count == 1) {
        message.first_time_ns = time_ns;
      }
      message.last_time_ns = time_ns;
      info_.last_time_ns = time_ns;
    }
    if (message.instance_field >= 0) {
      state.instances.set(payload[message.fields[static_cast<size_t>(message.instance_field)].offset]);
    }

    switch (state.special) {
      case Special::kNone:
        break;
      case Special::kVer:
        readVer(message, state, payload);
        break;
      case Special::kMsg:
        readMsg(message, state, payload);
        break;
      case Special::kGps:
        readGps(message, state, payload);
        break;
    }
  }

  void readVer(const MessageSchema& message, const MessageState& state, const uint8_t* payload) {
    if (state.ver_build >= 0) {
      detector_.setBuildId(payload[message.fields[static_cast<size_t>(state.ver_build)].offset]);
    }
    if (state.ver_firmware >= 0) {
      const FieldSchema& f = message.fields[static_cast<size_t>(state.ver_firmware)];
      detector_.setVerFirmware(readText(payload + f.offset, f.size));
    }
  }

  void readMsg(const MessageSchema& message, const MessageState& state, const uint8_t* payload) {
    if (state.msg_text < 0) {
      return;
    }
    const FieldSchema& f = message.fields[static_cast<size_t>(state.msg_text)];
    const std::string_view text = readText(payload + f.offset, f.size);
    if (!text.empty()) {
      detector_.offerMessage(text);
    }
  }

  void readGps(const MessageSchema& message, const MessageState& state, const uint8_t* payload) {
    if (info_.gps_offset_ns || message.time_field < 0 || state.gps_status < 0 || state.gps_ms < 0 ||
        state.gps_week < 0) {
      return;
    }
    const auto at = [&](int index) { return payload + message.fields[static_cast<size_t>(index)].offset; };
    const uint8_t status = *at(state.gps_status);
    const uint16_t week = readLe<uint16_t>(at(state.gps_week));
    const uint32_t ms = readLe<uint32_t>(at(state.gps_ms));
    if (status < kGpsFixed3D || week == 0 || ms >= kMsPerWeek) {
      return;
    }
    const uint64_t time_us = readLe<uint64_t>(at(message.time_field));
    const int64_t offset = gpsToUnixNs(week, ms) - static_cast<int64_t>(time_us * 1000U);
    if (offset > 0) {
      info_.gps_offset_ns = offset;
    }
  }

  /// Resolves the units and scales (UNIT / MULT / FMTU are complete now) and the instance list of one message.
  void finalizeSchema(MessageSchema& message, const MessageState& state) {
    for (FieldSchema& field : message.fields) {
      if (field.unit_id != '?' && field.unit_id != '-') {
        const auto unit = unit_table_.find(field.unit_id);
        if (unit != unit_table_.end()) {
          field.unit = unit->second;
        }
      }
      field.setScale(scaleOf(field));
    }

    for (size_t i = 0; i < state.instances.size(); i++) {
      if (state.instances.test(i)) {
        message.instances.push_back(static_cast<uint8_t>(i));
      }
    }
  }

  double scaleOf(const FieldSchema& field) const {
    if (field.isString() || field.mult_id == '-') {
      return 1.0;
    }
    if (field.mult_id == '?') {
      return formatImplicitScale(field.fmt);  // no multiplier from the log
    }
    const auto it = mult_table_.find(field.mult_id);
    return (it != mult_table_.end() && it->second != 0.0) ? it->second : 1.0;
  }

  LogInfo info_;
  std::array<MessageState, 256> state_;
  std::array<PendingFmtu, 256> pending_;
  std::array<bool, 256> pending_valid_{};
  std::unordered_map<char, std::string> unit_table_;
  std::map<char, double> mult_table_;
  VehicleDetector detector_;
};

}  // namespace pj_drone::ardupilot_new::detail
