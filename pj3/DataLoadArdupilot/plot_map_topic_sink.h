// SPDX-License-Identifier: MIT

#pragma once

#include <PlotJuggler/plotdata.h>

#include <cstdint>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "pj_drone_core/ardupilot_new/topic_sink.hpp"

// Writes the topics of pj_drone::ardupilot_new::decode() straight into the PlotJuggler 3 data map: one numeric series
// per numeric field and one string series per string field. The descriptions and units arrive with the declaration of a
// topic and become curve-list tooltips at once.
class PlotMapTopicSink : public pj_drone::ardupilot_new::TopicSink {
 public:
  PlotMapTopicSink(PJ::PlotDataMapRef& dest, bool official_compat) : _dest(dest), _official_compat(official_compat) {}

  size_t declareTopic(const pj_drone::ardupilot_new::TopicDecl& topic) override {
    namespace ap = pj_drone::ardupilot_new;
    Topic out;
    out.series.reserve(topic.fields.size());
    // The curve list looks a tooltip up by the group of a series, and shows it on the last node of the group path: the
    // series of every instance of a message share the group named after the message ("GPS" for "GPS/0").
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
      size_t topic, int64_t timestamp_ns, const pj_drone::ardupilot_new::SampleValue* values, size_t count) override {
    // The log stores microseconds; converting back keeps the exact value the log holds.
    const double t = static_cast<double>(timestamp_ns / 1000) * 1e-6;
    const auto& series = _topics[topic].series;
    for (size_t i = 0; i < count; i++) {
      // The column alternative always matches the value alternative: both derive from TopicField::type.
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
    return true;  // cancelling goes through the decode's progress callback
  }

 private:
  using Column = std::variant<PJ::PlotData*, PJ::StringSeries*>;

  struct Topic {
    std::vector<Column> series;     // one column per delivered field: a numeric or a string series
    PJ::PlotGroup::Ptr plot_group;  // the curve-list node of the message, shared by its instances
  };

  // Each series gets its field's description and unit as its tooltip.
  static void describe(const Column& column, const pj_drone::ardupilot_new::TopicField& field) {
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

  std::string displayName(const std::string& topic, const pj_drone::ardupilot_new::TopicField& field) const {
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
