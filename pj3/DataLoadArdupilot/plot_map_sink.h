// SPDX-License-Identifier: MIT

#pragma once

#include <PlotJuggler/plotdata.h>

#include <cstdint>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "pj_drone_core/ardupilot/parser.hpp"

// Writes the parser's groups straight into the PlotJuggler 3 data map: one numeric series per numeric field and one
// string series per string field. The parser's descriptions and units become curve-list tooltips.
class PlotMapSink : public pj_drone::ardupilot::SampleSink {
 public:
  PlotMapSink(PJ::PlotDataMapRef& dest, bool official_compat) : _dest(dest), _official_compat(official_compat) {}

  size_t declareGroup(const std::string& name, const std::vector<pj_drone::ardupilot::FieldSpec>& fields) override {
    Group group;
    group.series.reserve(fields.size());
    // The curve list looks a tooltip up by the group of a series, and shows it on the last node of the group path:
    // the series of every instance of a message share the group named after the message ("GPS" for "GPS/0").
    group.plot_group = _dest.getOrCreateGroup(name.substr(0, name.find('/')));
    for (const auto& field : fields) {
      if (field.type == pj_drone::ardupilot::ValueType::kString) {
        group.series.emplace_back(&_dest.getOrCreateStringSeries(displayName(name, field), group.plot_group));
      } else {
        group.series.emplace_back(&_dest.getOrCreateNumeric(displayName(name, field), group.plot_group));
      }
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

  // The message's description goes on its node of the curve list; each series gets its field's description and unit.
  void describeGroup(size_t group_id, const pj_drone::ardupilot::GroupDescription& description) override {
    const Group& group = _groups[group_id];
    if (!description.description.empty()) {
      group.plot_group->setAttribute(PJ::TOOL_TIP, QString::fromStdString(description.description));
    }
    for (size_t i = 0; i < group.series.size(); i++) {
      const pj_drone::ardupilot::FieldMetadata& field = description.fields[i];
      std::string tip = field.description;
      if (!field.unit.empty()) {
        tip += (tip.empty() ? "Unit: " : "\nUnit: ") + field.unit;
      }
      if (tip.empty()) {
        continue;
      }
      const QString text = QString::fromStdString(tip);
      std::visit([&](auto* s) { s->setAttribute(PJ::TOOL_TIP, text); }, group.series[i]);
    }
  }

 private:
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
    std::vector<Column> series;
    PJ::PlotGroup::Ptr plot_group;  // the curve-list node of the message, shared by its instances
  };
  std::vector<Group> _groups;
};
