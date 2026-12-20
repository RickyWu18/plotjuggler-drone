// SPDX-License-Identifier: MIT

#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <string_view>
#include <unordered_map>
#include <vector>

#include "pj_drone_core/ardupilot/walk/collector.hpp"
#include "pj_drone_core/ardupilot/walk/field_binding.hpp"
#include "pj_drone_core/ardupilot/walk/layout.hpp"

namespace pj_drone::ardupilot {

struct FieldInfo {
  std::string unit;
  double scale = 1.0;
  ValueType type = ValueType::kFloat64;  // as delivered: kFloat64 whenever scaled
};

struct MessageInfo {
  MessageLayout layout;
  std::vector<FieldInfo> fields;
  // A uint8 field with FMTU unit "#", else one labelled "I", "Instance" or "Inst".
  int instance_field = -1;
};

// FMTU may arrive before its message's FMT, so it is parked per id in pending_ until the FMT shows up.
class MessageInfoCollector final : public Collector {
 public:
  MessageInfoCollector();

  bool wants(const MessageLayout& layout) override;
  Action onRow(const RowView& row) override;

  MessageInfo info(const MessageLayout& layout) const;

 private:
  static constexpr size_t kFmtuColumns = 16;
  using FmtuIds = std::array<char, kFmtuColumns>;
  struct Ids {
    FmtuIds units;
    FmtuIds mults;
  };

  static FmtuIds idsOf(std::string_view text);
  static void merge(Ids& into, const Ids& from);
  void readUnit(const RowView& row);
  void readMult(const RowView& row);
  void readFmtu(const RowView& row);
  FieldInfo fieldInfo(const FormatInfo& format, char unit_id, char mult_id) const;

  FieldBinding<char> unit_id_{"UNIT.Id"};
  FieldBinding<std::string_view> unit_label_{"UNIT.Label"};
  FieldBinding<char> mult_id_{"MULT.Id"};
  FieldBinding<double> mult_value_{"MULT.Mult"};
  FieldBinding<int64_t> fmtu_type_{"FMTU.FmtType"};
  FieldBinding<std::string_view> fmtu_units_{"FMTU.UnitIds"};
  FieldBinding<std::string_view> fmtu_mults_{"FMTU.MultIds"};

  std::array<bool, 256> defined_{};
  std::array<Ids, 256> applied_;
  std::array<Ids, 256> pending_{};
  std::unordered_map<char, std::string> units_;
  std::map<char, double> mults_;
};

}  // namespace pj_drone::ardupilot
