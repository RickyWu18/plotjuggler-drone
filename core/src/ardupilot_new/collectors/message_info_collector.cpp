// SPDX-License-Identifier: MIT

#include "pj_drone_core/ardupilot_new/collectors/message_info_collector.hpp"

#include <utility>

namespace pj_drone::ardupilot_new {

namespace {

constexpr char kNoId = '?';  // FMTU gives no unit / multiplier
constexpr char kDimensionless = '-';
constexpr char kInstanceUnitId = '#';  // the FMTU unit ArduPilot gives a message's instance column

/// An unsigned one-byte field that FMTU gives the "#" unit, or labelled "I", "Instance" or "Inst".
bool isInstanceColumn(const FieldLayout& field, char unit_id) {
  const bool by_unit = unit_id == kInstanceUnitId;
  const bool by_label = field.name == "I" || field.name == "Instance" || field.name == "Inst";
  return (by_unit || by_label) && field.format->kind == FieldKind::kNumber && field.format->native == ValueType::kUint8;
}

}  // namespace

MessageInfoCollector::MessageInfoCollector() {
  // The built-in multiplier ids, so scaling works without MULT rows.
  mults_ = {{'?', 1.0},  {'-', 1.0},  {'0', 1.0},  {'A', 1e-1}, {'B', 1e-2}, {'C', 1e-3}, {'D', 1e-4},  {'E', 1e-5},
            {'F', 1e-6}, {'G', 1e-7}, {'I', 1e-9}, {'1', 1e1},  {'2', 1e2},  {'!', 3.6},  {'/', 3600.0}};
}

MessageInfoCollector::FmtuIds MessageInfoCollector::idsOf(std::string_view text) {
  FmtuIds ids{};
  for (size_t i = 0; i < text.size() && i < ids.size(); i++) {
    ids[i] = text[i];
  }
  return ids;
}

void MessageInfoCollector::merge(Ids& into, const Ids& from) {
  for (size_t i = 0; i < kFmtuColumns; i++) {
    if (from.units[i] != '\0') {
      into.units[i] = from.units[i];
    }
    if (from.mults[i] != '\0') {
      into.mults[i] = from.mults[i];
    }
  }
}

bool MessageInfoCollector::wants(const MessageLayout& layout) {
  // An FMTU that came before this FMT row applies now.
  const uint8_t id = layout.id;
  defined_[id] = true;
  applied_[id].units.fill(kNoId);
  applied_[id].mults.fill(kNoId);
  if (pending_[id]) {
    merge(applied_[id], *pending_[id]);
    pending_[id].reset();
  }
  return bindAll(layout, unit_id_, unit_label_) || bindAll(layout, mult_id_, mult_value_) ||
         bindAll(layout, fmtu_type_, fmtu_units_, fmtu_mults_);
}

Action MessageInfoCollector::onRow(const RowView& row) {
  if (unit_id_.bound(row)) {
    readUnit(row);
  } else if (mult_id_.bound(row)) {
    readMult(row);
  } else {
    readFmtu(row);
  }
  return Action::kContinue;
}

void MessageInfoCollector::readUnit(const RowView& row) {
  const char id = unit_id_.read(row);
  if (id != 0) {
    units_[id] = std::string(unit_label_.read(row));
  }
}

void MessageInfoCollector::readMult(const RowView& row) {
  const char id = mult_id_.read(row);
  if (id != 0) {
    mults_[id] = mult_value_.read(row);
  }
}

void MessageInfoCollector::readFmtu(const RowView& row) {
  const auto type = static_cast<uint8_t>(fmtu_type_.read(row));
  const Ids ids{idsOf(fmtu_units_.read(row)), idsOf(fmtu_mults_.read(row))};
  if (defined_[type]) {
    merge(applied_[type], ids);
  } else {
    pending_[type] = ids;  // the FMT row of this type has not come yet
  }
}

FieldInfo MessageInfoCollector::fieldInfo(const FormatInfo& format, char unit_id, char mult_id) const {
  FieldInfo field;
  if (unit_id != kNoId && unit_id != kDimensionless) {
    const auto unit = units_.find(unit_id);
    if (unit != units_.end()) {
      field.unit = unit->second;
    }
  }
  if (format.kind == FieldKind::kString || mult_id == kDimensionless) {
    field.scale = 1.0;
  } else if (mult_id == kNoId) {
    field.scale = format.implicit_scale;  // no multiplier from the log
  } else {
    const auto mult = mults_.find(mult_id);
    field.scale = (mult != mults_.end() && mult->second != 0.0) ? mult->second : 1.0;
  }
  if (format.kind == FieldKind::kString) {
    field.type = ValueType::kString;
  } else {
    field.type = field.scale != 1.0 ? ValueType::kFloat64 : format.native;
  }
  return field;
}

MessageInfo MessageInfoCollector::info(const MessageLayout& layout) const {
  const Ids& ids = applied_[layout.id];
  MessageInfo message;
  message.layout = layout;
  message.fields.reserve(layout.fields.size());
  for (size_t i = 0; i < layout.fields.size(); i++) {
    const FieldLayout& field = layout.fields[i];
    const char unit_id = i < kFmtuColumns ? ids.units[i] : kNoId;
    const char mult_id = i < kFmtuColumns ? ids.mults[i] : kNoId;
    message.fields.push_back(fieldInfo(*field.format, unit_id, mult_id));
    if (message.instance_field < 0 && isInstanceColumn(field, unit_id)) {
      message.instance_field = static_cast<int>(i);
    }
  }
  return message;
}

}  // namespace pj_drone::ardupilot_new
