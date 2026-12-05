#include "trajectory_settings.hpp"

#include <algorithm>
#include <cmath>
#include <nlohmann/json.hpp>
#include <numbers>
#include <pj_base/number_parse.hpp>
#include <type_traits>

namespace pj_drone::trajectory {

void to_json(nlohmann::json& j, const FieldRef& f) {
  j = nlohmann::json{{"dataset", f.dataset}, {"path", f.path}};
}

void from_json(const nlohmann::json& j, FieldRef& f) {
  f.dataset = j.at("dataset").get<std::string>();
  f.path = j.at("path").get<std::string>();
}

namespace {

constexpr double kDegToRad = std::numbers::pi / 180.0;

template <auto Field, int Count>
constexpr RadioSpec radioFor(std::string_view name) {
  using Enum = std::remove_reference_t<decltype(std::declval<Settings&>().*Field)>;
  return {
      name, Count, [](const Settings& s) { return static_cast<int>(s.*Field); },
      [](Settings& s, int i) { s.*Field = static_cast<Enum>(i); }};
}

int clampIndex(int value, int count) {
  return value >= 0 && value < count ? value : 0;
}

std::optional<double> parseFinite(const std::string& text) {
  const auto v = PJ::parseNumber<double>(text);
  if (!v || !std::isfinite(*v)) {
    return std::nullopt;
  }
  return v;
}

/// The factor of `unit`: its preset, or under Custom the number the user typed. An unused factor never fails.
template <typename Unit>
PJ::Expected<double> factor(Unit unit, const std::string& typed, bool used, std::string_view what) {
  if (unit != Unit::kCustom) {
    return presetScale(unit);
  }
  const auto v = parseFinite(typed);
  if (v && *v != 0.0) {
    return *v;
  }
  if (!used) {
    return 1.0;
  }
  return PJ::unexpected("the " + std::string(what) + " unit factor must be a number other than zero");
}

}  // namespace

const std::array<RadioSpec, 12> kRadios{
    radioFor<&Settings::position_kind, 2>("position_kind"),
    radioFor<&Settings::axes, 2>("axes"),
    radioFor<&Settings::length_unit, 5>("length_unit"),
    radioFor<&Settings::geo_unit, 4>("geo_unit"),
    radioFor<&Settings::attitude_kind, 4>("attitude_kind"),
    radioFor<&Settings::angle_unit, 3>("angle_unit"),
    radioFor<&Settings::vehicle_axes, 2>("vehicle_axes"),
    radioFor<&Settings::origin_mode, 3>("origin_mode"),
    radioFor<&Settings::anchor_length_unit, 5>("anchor_length_unit"),
    radioFor<&Settings::anchor_geo_unit, 4>("anchor_geo_unit"),
    radioFor<&Settings::time_style, 2>("time_style"),
    radioFor<&Settings::vehicle_model, 3>("vehicle_model"),
};

const std::array<TextSpec, 8> kTexts{{
    {"world_frame_edit", "world_frame", &Settings::world_frame},
    {"name_edit", "name", &Settings::name},
    {"length_scale_edit", "length_scale", &Settings::length_scale},
    {"geo_scale_edit", "geo_scale", &Settings::geo_scale},
    {"angle_scale_edit", "angle_scale", &Settings::angle_scale},
    {"anchor_length_scale_edit", "anchor_length_scale", &Settings::anchor_length_scale},
    {"anchor_geo_scale_edit", "anchor_geo_scale", &Settings::anchor_geo_scale},
    {"model_size_edit", "model_size", &Settings::model_size},
}};

double presetScale(LengthUnit unit) {
  switch (unit) {
    case LengthUnit::kMillimetre:
      return 1e-3;
    case LengthUnit::kCentimetre:
      return 1e-2;
    case LengthUnit::kMetre:
      return 1.0;
    case LengthUnit::kFoot:
      return 0.3048;
    case LengthUnit::kCustom:
      break;
  }
  return 1.0;
}

double presetScale(AngleUnit unit) {
  return unit == AngleUnit::kDegree ? kDegToRad : 1.0;
}

double presetScale(GeoUnit unit) {
  switch (unit) {
    case GeoUnit::kDegE7:
      return 1e-7;
    case GeoUnit::kRadian:
      return 1.0 / kDegToRad;
    case GeoUnit::kDegree:
    case GeoUnit::kCustom:
      break;
  }
  return 1.0;
}

std::string saveSettings(const Settings& s) {
  nlohmann::json j;
  for (const RadioSpec& radio : kRadios) {
    j[std::string(radio.name)] = radio.get(s);
  }
  for (const TextSpec& text : kTexts) {
    j[std::string(text.json_key)] = s.*text.field;
  }
  j["world_select"] = s.world_select;
  j["range"] = std::array<int, 2>{s.range_lower, s.range_upper};
  j["pos_fields"] = s.pos_fields;
  j["att_fields"] = s.att_fields;
  j["origin"] = s.origin;
  return j.dump();
}

std::optional<Settings> loadSettings(std::string_view json) {
  const auto j = nlohmann::json::parse(json, nullptr, false);
  if (j.is_discarded() || !j.is_object()) {
    return std::nullopt;
  }
  try {
    Settings s;
    for (const RadioSpec& radio : kRadios) {
      const std::string key(radio.name);
      radio.set(s, clampIndex(j.value(key, radio.get(s)), radio.count));
    }
    for (const TextSpec& text : kTexts) {
      s.*text.field = j.value(std::string(text.json_key), s.*text.field);
    }
    s.world_select = j.value("world_select", s.world_select);
    const auto range = j.value("range", std::array<int, 2>{0, kSliderSteps});
    s.range_lower = std::clamp(range[0], 0, kSliderSteps);
    s.range_upper = std::clamp(range[1], 0, kSliderSteps);
    s.pos_fields = j.value("pos_fields", s.pos_fields);
    s.att_fields = j.value("att_fields", s.att_fields);
    s.origin = j.value("origin", s.origin);
    return s;
  } catch (const nlohmann::json::exception&) {
    return std::nullopt;
  }
}

PJ::Expected<Config> configFrom(const Settings& s) {
  Config c;
  c.position_kind = s.position_kind;
  c.axes = s.axes;
  c.attitude_kind = s.attitude_kind;
  c.origin_mode = s.origin_mode;
  c.vehicle_frame = s.vehicle_axes;

  const auto metres = factor(s.length_unit, s.length_scale, true, "length");
  if (!metres) {
    return PJ::unexpected(metres.error());
  }
  const auto degrees = factor(s.geo_unit, s.geo_scale, s.wgs84(), "latitude / longitude");
  if (!degrees) {
    return PJ::unexpected(degrees.error());
  }
  const auto radians = factor(s.angle_unit, s.angle_scale, usesAngles(s.attitude_kind), "angle");
  if (!radians) {
    return PJ::unexpected(radians.error());
  }
  c.metres_per_unit = *metres;
  c.degrees_per_unit = *degrees;
  c.radians_per_unit = *radians;

  if (c.origin_mode == OriginMode::kCustom) {
    const auto anchor_metres = factor(s.anchor_length_unit, s.anchor_length_scale, true, "anchor length");
    if (!anchor_metres) {
      return PJ::unexpected(anchor_metres.error());
    }
    const auto anchor_degrees = factor(s.anchor_geo_unit, s.anchor_geo_scale, s.wgs84(), "anchor latitude / longitude");
    if (!anchor_degrees) {
      return PJ::unexpected(anchor_degrees.error());
    }
    std::array<double, 3> o{};
    for (size_t i = 0; i < o.size(); ++i) {
      const auto v = parseFinite(s.origin[i]);
      if (!v) {
        return PJ::unexpected("the custom origin needs three numbers");
      }
      o[i] = *v;
    }
    if (s.wgs84()) {
      c.custom_origin = {o[0] * *anchor_degrees, o[1] * *anchor_degrees, o[2] * *anchor_metres};
      if (std::abs(c.custom_origin.x) > 90.0 || std::abs(c.custom_origin.y) > 180.0) {
        return PJ::unexpected("the custom origin needs a latitude in [-90, 90] and a longitude in [-180, 180] degrees");
      }
    } else {
      const Vec3 typed = *anchor_metres * Vec3{o[0], o[1], o[2]};
      c.custom_origin = s.axes == WorldAxes::kEnu ? swapNedEnu(typed) : typed;
    }
  }
  return c;
}

PJ::Expected<double> modelSize(const Settings& s) {
  if (s.vehicle_model == VehicleModel::kNone) {
    return 1.0;
  }
  const auto v = parseFinite(s.model_size);
  if (!v || *v <= 0.0) {
    return PJ::unexpected("the model size must be a number of metres above zero");
  }
  return *v;
}

std::optional<TimeSpan> sliderSpan(const Inputs& inputs, AttitudeKind kind) {
  const auto span = commonSpan(inputs, kind);
  if (!span || span->first == span->second) {
    return std::nullopt;
  }
  return span;
}

int64_t stepToNs(const TimeSpan& span, int step) {
  return span.first + static_cast<int64_t>(std::llround(
                          static_cast<double>(span.second - span.first) * step / static_cast<double>(kSliderSteps)));
}

void applyRange(const Settings& s, const TimeSpan& span, Config& config) {
  if (s.range_lower > 0) {
    config.start_ns = stepToNs(span, s.range_lower);
  }
  if (s.range_upper < kSliderSteps) {
    config.end_ns = stepToNs(span, s.range_upper);
  }
}

}  // namespace pj_drone::trajectory
