// SPDX-License-Identifier: MIT

#pragma once

#include <PlotJuggler/plotdata.h>

#include <cstdint>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "pj_drone_core/ardupilot/topic_sink.hpp"

class PlotMapTopicSink : public pj_drone::ardupilot::TopicSink {
 public:
  PlotMapTopicSink(PJ::PlotDataMapRef& dest, bool official_compat) : _dest(dest), _official_compat(official_compat) {}

  size_t declareTopic(const pj_drone::ardupilot::TopicDecl& topic) override {
    namespace ap = pj_drone::ardupilot;
    Topic out;
    out.series.reserve(topic.fields.size());
    // Instances share one group ("GPS" for "GPS/0") because the curve list shows a group's tooltip on its last node.
    out.plot_group = _dest.getOrCreateGroup(topic.name.substr(0, topic.name.find('/')));
    if (!topic.description.empty()) {
      out.plot_group->setAttribute(PJ::TOOL_TIP, QString::fromStdString(topic.description));
    }
    for (const ap::TopicField& field : topic.fields) {
      Column column;
      if (field.type == ap::ValueType::kString) {
        column = &_dest.getOrCreateStringSeries(displayName(topic.name, field), out.plot_group);
      } else {
        column = &_dest.getOrCreateNumeric(displayName(topic.name, field), out.plot_group);
      }
      describe(column, field);
      out.series.push_back(column);
    }
    _topics.push_back(std::move(out));
    return _topics.size() - 1;
  }

  bool append(
      size_t topic, int64_t timestamp_ns, const pj_drone::ardupilot::SampleValue* values, size_t count) override {
    // Back to whole microseconds first so the value matches the log exactly.
    const double t = static_cast<double>(timestamp_ns / 1000) * 1e-6;
    const auto& series = _topics[topic].series;
    for (size_t i = 0; i < count; i++) {
      // std::get cannot throw: column and value types both derive from TopicField::type.
      std::visit(
          [&](auto x) {
            if constexpr (std::is_same_v<decltype(x), std::string_view>) {
              std::get<PJ::StringSeries*>(series[i])->pushBack(std::make_pair(t, PJ::StringRef(x)));
            } else {
              std::get<PJ::PlotData*>(series[i])->pushBack({t, static_cast<double>(x)});
            }
          },
          values[i]);
    }
    return true;
  }

 private:
  using Column = std::variant<PJ::PlotData*, PJ::StringSeries*>;

  struct Topic {
    std::vector<Column> series;
    PJ::PlotGroup::Ptr plot_group;
  };

  static void describe(const Column& column, const pj_drone::ardupilot::TopicField& field) {
    std::string tip = field.description;
    if (!field.unit.empty()) {
      tip += (tip.empty() ? "Unit: " : "\nUnit: ") + field.unit;
    }
    if (tip.empty()) {
      return;
    }
    const QString text = QString::fromStdString(tip);
    std::visit([&](auto* s) { s->setAttribute(PJ::TOOL_TIP, text); }, column);
  }

  std::string displayName(const std::string& topic, const pj_drone::ardupilot::TopicField& field) const {
    std::string key = topic + "/" + field.name;
    if (_official_compat) {
      key.insert(key.begin(), '/');
    }
    return key;
  }

  PJ::PlotDataMapRef& _dest;
  bool _official_compat;
  std::vector<Topic> _topics;
};
