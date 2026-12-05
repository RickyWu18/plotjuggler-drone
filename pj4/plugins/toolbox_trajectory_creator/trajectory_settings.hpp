#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <pj_base/expected.hpp>
#include <string>
#include <string_view>
#include <utility>

#include "trajectory_builder.hpp"
#include "vehicle_model.hpp"

// What the user chooses in the panel, how it is saved, and the builder Config it stands for.

namespace pj_drone::trajectory {

/// Units the panel offers. Each ends with kCustom, whose factor is the number the user typed.
enum class LengthUnit { kMillimetre, kCentimetre, kMetre, kFoot, kCustom };
enum class AngleUnit { kRadian, kDegree, kCustom };
/// Unit of WGS84 latitude and longitude.
enum class GeoUnit { kDegree, kDegE7, kRadian, kCustom };
enum class TimeStyle { kSeconds, kClock };

/// What one unit is worth in metres, radians or degrees. kCustom has no preset and returns 1.
double presetScale(LengthUnit unit);
double presetScale(AngleUnit unit);
double presetScale(GeoUnit unit);

constexpr size_t kPositionFields = 3;
constexpr size_t kAttitudeFields = 4;
constexpr int kSliderSteps = 10000;

/// A series dropped on an input field. Stored by dataset name and series path, so a configuration can be restored
/// before the data it refers to is loaded.
struct FieldRef {
  std::string dataset;
  std::string path;

  bool empty() const {
    return path.empty();
  }
};

struct Settings {
  PositionKind position_kind = PositionKind::kCartesian;
  WorldAxes axes = WorldAxes::kNed;
  /// The Cartesian unit, or the altitude unit of WGS84 input.
  LengthUnit length_unit = LengthUnit::kMetre;
  GeoUnit geo_unit = GeoUnit::kDegree;
  std::array<FieldRef, kPositionFields> pos_fields;
  AttitudeKind attitude_kind = AttitudeKind::kNone;
  std::array<FieldRef, kAttitudeFields> att_fields;
  AngleUnit angle_unit = AngleUnit::kDegree;
  /// The factor typed under each Custom unit, as the user typed it.
  std::string length_scale = "1";
  std::string angle_scale = "1";
  std::string geo_scale = "1";
  OriginMode origin_mode = OriginMode::kAuto;
  /// The custom origin, as typed: x/y/z in the input axes, or latitude/longitude/altitude.
  std::array<std::string, 3> origin;
  /// Units of the custom origin, independent of the input units: its Cartesian unit or WGS84 altitude unit, and its
  /// WGS84 latitude/longitude unit.
  LengthUnit anchor_length_unit = LengthUnit::kMetre;
  GeoUnit anchor_geo_unit = GeoUnit::kDegree;
  std::string anchor_length_scale = "1";
  std::string anchor_geo_scale = "1";
  /// Time range handles, in 0..kSliderSteps of the span where every input series has data.
  int range_lower = 0;
  int range_upper = kSliderSteps;
  TimeStyle time_style = TimeStyle::kSeconds;
  VehicleFrame vehicle_axes = VehicleFrame::kFrd;
  VehicleModel vehicle_model = VehicleModel::kNone;
  std::string model_size = "5";       // metres, as typed
  std::string world_frame = "world";  // name of a new world
  std::string world_select;           // an existing world of the dataset; empty = a new world
  std::string name;                   // also the vehicle frame

  bool wgs84() const {
    return position_kind == PositionKind::kWgs84;
  }

  size_t attitudeCount() const {
    return attitudeSeriesCount(attitude_kind);
  }
};

/// An exclusive choice, saved under `name` and drawn as one radio button per option, named `<name>_radio<i>`. The
/// index of a button is the value of the matching enum.
struct RadioSpec {
  std::string_view name;
  int count;
  int (*get)(const Settings&);
  void (*set)(Settings&, int);
};

/// A free-text setting, saved under `json_key` and edited in `widget`.
struct TextSpec {
  std::string_view widget;
  std::string_view json_key;
  std::string Settings::* field;
};

extern const std::array<RadioSpec, 12> kRadios;
extern const std::array<TextSpec, 8> kTexts;

std::string saveSettings(const Settings& settings);
/// nullopt for anything but a JSON object with the saved shape. Missing keys keep their defaults.
std::optional<Settings> loadSettings(std::string_view json);

/// The builder's configuration for these settings, without a time range. Errors name what the user must fix.
PJ::Expected<Config> configFrom(const Settings& settings);

/// The vehicle model's size in metres: a finite number above zero. Not checked without a model.
PJ::Expected<double> modelSize(const Settings& settings);

using TimeSpan = std::pair<int64_t, int64_t>;

/// The span the time range handles cover: where every input series has data, when that lasts.
std::optional<TimeSpan> sliderSpan(const Inputs& inputs, AttitudeKind kind);

/// The absolute time at handle position `step` of `span`.
int64_t stepToNs(const TimeSpan& span, int step);

/// Limits `config` to the handles' part of `span`. A handle at its end sets no limit.
void applyRange(const Settings& settings, const TimeSpan& span, Config& config);

}  // namespace pj_drone::trajectory
