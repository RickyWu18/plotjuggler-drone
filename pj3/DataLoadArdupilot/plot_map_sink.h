// SPDX-License-Identifier: MIT

#pragma once

#include <PlotJuggler/plotdata.h>

#include <cstdint>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "pj_drone_core/ardupilot/log_metadata.hpp"
#include "pj_drone_core/ardupilot/parser.hpp"

// Writes the parser's groups straight into the PlotJuggler 3 data map: one numeric series per numeric field and one
// string series per string field. describe() then attaches the built-in descriptions and units as curve-list tooltips.
class PlotMapSink : public pj_drone::ardupilot::SampleSink {
 public:
  PlotMapSink(PJ::PlotDataMapRef& dest, bool official_compat) : _dest(dest), _official_compat(official_compat) {}

  size_t declareGroup(const std::string& name, const std::vector<pj_drone::ardupilot::FieldSpec>& fields) override {
    Group group;
    group.name = name;
    group.series.reserve(fields.size());
    // The curve list looks a tooltip up by the group of a series, and shows it on the last node of the group path:
    // the series of every instance of a message share the group named after the message ("GPS" for "GPS/0").
    const PJ::PlotGroup::Ptr plot_group = _dest.getOrCreateGroup(name.substr(0, name.find('/')));
    for (const auto& field : fields) {
      if (field.type == pj_drone::ardupilot::ValueType::kString) {
        group.series.emplace_back(&_dest.getOrCreateStringSeries(displayName(name, field), plot_group));
      } else {
        group.series.emplace_back(&_dest.getOrCreateNumeric(displayName(name, field), plot_group));
      }
      group.field_names.push_back(field.name);
      group.log_units.push_back(field.unit);
    }
    _groups.push_back(std::move(group));
    return _groups.size() - 1;
  }

  bool append(
      size_t group, int64_t timestamp_ns, const pj_drone::ardupilot::SampleValue* values, size_t count) override {
    // The log stores microseconds; converting back keeps the exact value the log holds.
    const double t = static_cast<double>(timestamp_ns / 1000) * 1e-6;
    const auto& series = _groups[group].series;
    for (size_t i = 0; i < count; i++) {
      // The column alternative always matches the value alternative: both derive from FieldSpec::type.
      std::visit(
          [&](auto x) {
            if constexpr (std::is_same_v<decltype(x), std::string_view>) {
              // Empty strings are dropped by StringSeries::pushBack.
              std::get<PJ::StringSeries*>(series[i])->pushBack(std::make_pair(t, PJ::StringRef(x)));
            } else {
              std::get<PJ::PlotData*>(series[i])->pushBack({t, static_cast<double>(x)});
            }
          },
          values[i]);
    }
    return true;  // cancelling goes through the parser's progress callback
  }

  // Sets the tooltips the metadata describes: on a message's node of the curve list its description, on each series its
  // field description and its unit (the one the log declares, else the metadata's). What it does not know stays
  // untouched.
  void describe(const pj_drone::ardupilot::LogMetadata& metadata) {
    for (const Group& group : _groups) {
      const auto* message = pj_drone::ardupilot::findMessageMetadata(metadata, group.name);
      if (message == nullptr) {
        continue;
      }
      if (!message->description.empty()) {
        const std::string message_name = group.name.substr(0, group.name.find('/'));
        _dest.getOrCreateGroup(message_name)->setAttribute(PJ::TOOL_TIP, QString::fromStdString(message->description));
      }
      for (size_t i = 0; i < group.series.size(); i++) {
        const auto found = message->fields.find(group.field_names[i]);
        const pj_drone::ardupilot::FieldMetadata none;
        const auto& field = found == message->fields.end() ? none : found->second;
        // The unit the log declares wins: it is the one this file's values are in. The metadata's fills the gaps.
        const std::string& unit = group.log_units[i].empty() ? field.unit : group.log_units[i];
        std::string tip = field.description;
        appendLine(tip, unit.empty() ? std::string() : "Unit: " + unit);
        if (tip.empty()) {
          continue;
        }
        const QString text = QString::fromStdString(tip);
        std::visit([&](auto* s) { s->setAttribute(PJ::TOOL_TIP, text); }, group.series[i]);
      }
    }
  }

 private:
  static void appendLine(std::string& text, const std::string& line) {
    if (line.empty()) {
      return;
    }
    if (!text.empty()) {
      text.push_back('\n');
    }
    text += line;
  }

  std::string displayName(const std::string& group, const pj_drone::ardupilot::FieldSpec& field) const {
    std::string key = group + "/" + field.name;
    if (_official_compat) {
      key.insert(key.begin(), '/');
    }
    return key;
  }

  PJ::PlotDataMapRef& _dest;
  bool _official_compat;
  // One column per delivered field: a numeric or a string series.
  using Column = std::variant<PJ::PlotData*, PJ::StringSeries*>;
  struct Group {
    std::string name;                     // as declared by the parser, "GPS/0" for an instance of message GPS
    std::vector<Column> series;
    std::vector<std::string> field_names;  // the name the log gives series[i]
    std::vector<std::string> log_units;    // the unit the log gives series[i]; empty when it gives none
  };
  std::vector<Group> _groups;
};
