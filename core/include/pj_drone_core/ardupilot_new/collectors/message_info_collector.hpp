// SPDX-License-Identifier: MIT

#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "pj_drone_core/ardupilot_new/walk/collector.hpp"
#include "pj_drone_core/ardupilot_new/walk/field_binding.hpp"
#include "pj_drone_core/ardupilot_new/walk/layout.hpp"

namespace pj_drone::ardupilot_new {

/// What the log says about one field once it has been read whole (UNIT / MULT / FMTU rows may come late).
struct FieldInfo {
  std::string unit;                      // resolved through UNIT; empty when the log gives none
  double scale = 1.0;                    // the unit multiplier: FMTU / MULT, else the format's implicit one
  ValueType type = ValueType::kFloat64;  // as delivered: kString for a string, kFloat64 when scaled, else native
};

/// One message type of the log: its layout and what the log says about its fields.
struct MessageInfo {
  MessageLayout layout;
  std::vector<FieldInfo> fields;  // one per layout.fields entry
  /// The instance column: the first unsigned one-byte field FMTU gives the "#" unit, or else labelled "I", "Instance"
  /// or "Inst"; -1 for a message without instances.
  int instance_field = -1;
};

/// UNIT, MULT and FMTU rows: the unit and multiplier tables and the unit / multiplier id of each field, from which
/// info() makes a message's MessageInfo. FMTU may come before the FMT row of its message or after its data: what it
/// says is kept per message id either way, and info() uses what the whole walk has read.
class MessageInfoCollector final : public Collector {
 public:
  MessageInfoCollector();

  bool wants(const MessageLayout& layout) override;
  Action onRow(const RowView& row) override;

  /// What the walk has learned about `layout`'s message.
  MessageInfo info(const MessageLayout& layout) const;

 private:
  static constexpr size_t kFmtuColumns = 16;  // FMTU's UnitIds / MultIds hold one character per field, 16 at most
  using FmtuIds = std::array<char, kFmtuColumns>;
  struct Ids {
    FmtuIds units;
    FmtuIds mults;
  };

  static FmtuIds idsOf(std::string_view text);
  static void merge(Ids& into, const Ids& from);  // the non-zero characters of `from` replace those of `into`
  void readUnit(const RowView& row);
  void readMult(const RowView& row);
  void readFmtu(const RowView& row);
  /// The unit, scale and delivered type of one field, from the tables the walk has read.
  FieldInfo fieldInfo(const FormatInfo& format, char unit_id, char mult_id) const;

  FieldBinding<char> unit_id_{"UNIT.Id"};
  FieldBinding<std::string_view> unit_label_{"UNIT.Label"};
  FieldBinding<char> mult_id_{"MULT.Id"};
  FieldBinding<double> mult_value_{"MULT.Mult"};
  FieldBinding<int64_t> fmtu_type_{"FMTU.FmtType"};
  FieldBinding<std::string_view> fmtu_units_{"FMTU.UnitIds"};
  FieldBinding<std::string_view> fmtu_mults_{"FMTU.MultIds"};

  std::array<bool, 256> defined_{};
  std::array<Ids, 256> applied_;                 // of defined ids
  std::array<std::optional<Ids>, 256> pending_;  // the last FMTU of an id whose FMT has not come yet
  std::unordered_map<char, std::string> units_;
  std::map<char, double> mults_;
};

}  // namespace pj_drone::ardupilot_new
