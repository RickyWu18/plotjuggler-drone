#include "trajectory_dialog.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <pj_plugins/sdk/widget_data.hpp>

#include "trajectory_creator_manifest.hpp"
#include "trajectory_creator_ui.hpp"

namespace pj_drone::trajectory {
namespace {

std::string radioName(std::string_view radio, int index) {
  return std::string(radio) + "_radio" + std::to_string(index);
}

const RadioSpec& radioSpec(std::string_view name) {
  return *std::find_if(kRadios.begin(), kRadios.end(), [&](const RadioSpec& r) { return r.name == name; });
}

void setRadioVisible(PJ::WidgetData& wd, std::string_view name, bool visible) {
  for (int i = 0; i < radioSpec(name).count; ++i) {
    wd.setVisible(radioName(name, i), visible);
  }
  wd.setVisible(std::string(name) + "_label", visible);
}

/// The factor box `<quantity>_scale_edit` next to a unit selector: a preset's factor, locked, or under Custom the
/// number the user typed.
void setScaleEdit(
    PJ::WidgetData& wd, std::string_view quantity, bool visible, bool custom, double preset, const std::string& typed) {
  const std::string edit = std::string(quantity) + "_scale_edit";
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.10g", preset);
  wd.setVisible(edit, visible).setEnabled(edit, custom).setReadOnly(edit, !custom).setText(edit, custom ? typed : buf);
}

void setFieldEdit(PJ::WidgetData& wd, const std::string& name, const FieldRef& field) {
  wd.setDropTarget(name).setText(name, field.empty() ? "" : field.dataset + ":" + field.path);
}

std::string sizeText(double metres) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%g", metres);
  return buf;
}

std::string formatFixed(double value, int decimals) {
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.*f", decimals, value);
  return buf;
}

/// A length of time, as plain seconds or as `H:mm:ss.mmm`.
std::string formatDuration(double seconds, bool clock) {
  seconds = std::max(seconds, 0.0);
  if (!clock) {
    return formatFixed(seconds, 3) + " s";
  }
  const auto millis = static_cast<int64_t>(std::llround(seconds * 1000.0));
  char buf[48];
  std::snprintf(
      buf, sizeof(buf), "%lld:%02lld:%02lld.%03lld", static_cast<long long>(millis / 3600000),
      static_cast<long long>(millis / 60000 % 60), static_cast<long long>(millis / 1000 % 60),
      static_cast<long long>(millis % 1000));
  return buf;
}

/// A time on the PlotJuggler display axis, as plain seconds or as a clock. A clock value below one year after the epoch
/// is an elapsed time, printed as a duration, like the app's own time labels.
std::string formatDisplayTime(double seconds, bool clock) {
  if (!clock) {
    return formatFixed(seconds, 3) + " s";
  }
  constexpr double kMinWallClockSeconds = 365.0 * 86400.0;
  const bool duration = std::abs(seconds) < kMinWallClockSeconds;
  const double whole = std::floor(seconds);
  const auto millis = static_cast<int>(std::llround((seconds - whole) * 1000.0));
  auto total = static_cast<int64_t>(whole) + millis / 1000;
  const int ms = millis % 1000;
  if (!duration) {
    total = ((total % 86400) + 86400) % 86400;  // UTC time of day
  }
  char buf[48];
  std::snprintf(
      buf, sizeof(buf), duration ? "%lld:%02lld:%02lld.%03d" : "%02lld:%02lld:%02lld.%03d",
      static_cast<long long>(total / 3600), static_cast<long long>(total / 60 % 60), static_cast<long long>(total % 60),
      ms);
  return std::string(buf) + (duration ? "" : " UTC");
}

std::array<std::string, kAttitudeFields> attitudeLabels(AttitudeKind kind) {
  switch (kind) {
    case AttitudeKind::kHeading:
      return {"Heading", "", "", ""};
    case AttitudeKind::kRpy:
      return {"Roll", "Pitch", "Yaw", ""};
    case AttitudeKind::kQuaternion:
      return {"w", "x", "y", "z"};
    case AttitudeKind::kNone:
      break;
  }
  return {};
}

/// The topic of position series `index`; empty while it is not set or not in the catalog.
std::string positionTopic(const Settings& s, const Catalog& catalog, size_t index) {
  const FieldRef& f = s.pos_fields[index];
  const DatasetFields* dataset = datasetNamed(catalog, f.dataset);
  const NumericField* field = dataset == nullptr ? nullptr : dataset->field(f.path);
  return field == nullptr ? std::string() : field->topic;
}

/// The topic of the X (latitude) series; empty while it is not set or not in the catalog.
std::string xTopic(const Settings& s, const Catalog& catalog) {
  return positionTopic(s, catalog, 0);
}

/// A hint when the horizontal components come from two topics: y is interpolated onto the timestamps of x.
std::string topicHint(const Settings& s, const Catalog& catalog) {
  const std::string x = positionTopic(s, catalog, 0);
  const std::string y = positionTopic(s, catalog, 1);
  if (x.empty() || y.empty() || x == y) {
    return {};
  }
  return std::string(s.wgs84() ? "Lon" : "Y") + " is from another topic; interpolation may distort slightly.";
}

std::string anchorText(const WorldAnchor& anchor) {
  const Vec3& p = anchor.point;
  return anchor.wgs84 ? "Coordinates: WGS84\nPosition: latitude " + formatFixed(p.x, 8) + ", longitude " +
                            formatFixed(p.y, 8) + ", altitude " + formatFixed(p.z, 3) + " m"
                      : "Coordinates: Cartesian (NED)\nPosition: " + formatFixed(p.x, 3) + ", " + formatFixed(p.y, 3) +
                            ", " + formatFixed(p.z, 3) + " m";
}

/// The names of the x / y / z axes of Cartesian input, so the field shows which way each one points.
std::array<const char*, 3> cartesianAxisNames(WorldAxes axes) {
  return axes == WorldAxes::kEnu ? std::array<const char*, 3>{"X (east)", "Y (north)", "Z (up)"}
                                 : std::array<const char*, 3>{"X (north)", "Y (east)", "Z (down)"};
}

}  // namespace

std::string TrajectoryDialog::manifest() const {
  return kTrajectoryCreatorManifest;
}

std::string TrajectoryDialog::ui_content() const {
  return kTrajectoryCreatorUi;
}

std::string TrajectoryDialog::widget_data() {
  PJ::WidgetData wd;
  const Settings& s = settings_;
  const bool wgs84 = s.wgs84();

  for (const RadioSpec& radio : kRadios) {
    for (int i = 0; i < radio.count; ++i) {
      wd.setChecked(radioName(radio.name, i), i == radio.get(s));
    }
  }
  for (const TextSpec& text : kTexts) {
    wd.setText(text.widget, s.*text.field);
  }

  wd.setDropTarget("positionGroup").setDropTarget("attitudeGroup");
  setRadioVisible(wd, "axes", !wgs84);
  // The length unit is the Cartesian unit, or the altitude unit of WGS84 input.
  setRadioVisible(wd, "length_unit", true);
  setRadioVisible(wd, "geo_unit", wgs84);
  wd.setText("length_unit_label", wgs84 ? "Altitude unit" : "Unit");
  setScaleEdit(wd, "length", true, s.length_unit == LengthUnit::kCustom, presetScale(s.length_unit), s.length_scale);
  setScaleEdit(wd, "geo", wgs84, s.geo_unit == GeoUnit::kCustom, presetScale(s.geo_unit), s.geo_scale);
  const auto pos_labels = wgs84 ? std::array<const char*, kPositionFields>{"Latitude", "Longitude", "Altitude"}
                                : cartesianAxisNames(s.axes);
  for (size_t i = 0; i < kPositionFields; ++i) {
    const std::string base = "pos" + std::to_string(i + 1);
    wd.setText(base + "_label", pos_labels[i]);
    setFieldEdit(wd, base + "_edit", s.pos_fields[i]);
  }

  const std::string hint = topicHint(s, catalog_);
  wd.setVisible("pos_topic_hint_label", !hint.empty()).setText("pos_topic_hint_label", hint);

  const auto att_labels = attitudeLabels(s.attitude_kind);
  for (size_t i = 0; i < kAttitudeFields; ++i) {
    const std::string base = "att" + std::to_string(i + 1);
    const bool shown = i < s.attitudeCount();
    wd.setVisible(base + "_label", shown).setVisible(base + "_edit", shown);
    if (shown) {
      wd.setText(base + "_label", att_labels[i]);
    }
    setFieldEdit(wd, base + "_edit", s.att_fields[i]);
  }
  const bool angles = usesAngles(s.attitude_kind);
  setRadioVisible(wd, "angle_unit", angles);
  setScaleEdit(wd, "angle", angles, s.angle_unit == AngleUnit::kCustom, presetScale(s.angle_unit), s.angle_scale);

  const std::vector<std::string> worlds = worldNames();
  std::vector<std::string> world_items{"New"};
  world_items.insert(world_items.end(), worlds.begin(), worlds.end());
  const auto selected = std::find(worlds.begin(), worlds.end(), s.world_select);
  wd.setItems("world_combo", world_items)
      .setCurrentIndex("world_combo", selected == worlds.end() ? 0 : static_cast<int>(selected - worlds.begin()) + 1);

  const WorldAnchor* existing = selectedWorld(s, catalog_);
  const bool new_world = existing == nullptr;
  wd.setVisible("world_frame_label", new_world)
      .setVisible("world_frame_edit", new_world)
      .setVisible("anchor_label", !new_world);
  setRadioVisible(wd, "origin_mode", new_world);
  if (existing != nullptr) {
    wd.setText("anchor_label", anchorText(*existing));
  }
  const bool custom_origin = new_world && s.origin_mode == OriginMode::kCustom;
  setRadioVisible(wd, "anchor_length_unit", custom_origin);
  setRadioVisible(wd, "anchor_geo_unit", custom_origin && wgs84);
  wd.setText("anchor_length_unit_label", wgs84 ? "Altitude unit" : "Unit");
  setScaleEdit(
      wd, "anchor_length", custom_origin, s.anchor_length_unit == LengthUnit::kCustom,
      presetScale(s.anchor_length_unit), s.anchor_length_scale);
  setScaleEdit(
      wd, "anchor_geo", custom_origin && wgs84, s.anchor_geo_unit == GeoUnit::kCustom, presetScale(s.anchor_geo_unit),
      s.anchor_geo_scale);
  const std::array<const char*, 3> origin_labels{"Anchor latitude", "Anchor longitude", "Anchor altitude"};
  const auto origin_axes = cartesianAxisNames(s.axes);
  for (size_t i = 0; i < 3; ++i) {
    const std::string base = "origin" + std::to_string(i + 1);
    wd.setVisible(base + "_label", custom_origin).setVisible(base + "_edit", custom_origin);
    const std::string origin_label = wgs84 ? origin_labels[i] : "Anchor " + std::string(origin_axes[i]);
    wd.setText(base + "_label", origin_label).setText(base + "_edit", s.origin[i]);
  }

  const bool stream = isStream(s.pos_fields[0].dataset);
  // Bounds reset the handles in the host, so bounds come first. No time span is sent: with one, the host draws its
  // own duration labels above the handles, and the note below shows the times in the chosen style instead.
  wd.setRangeSliderBounds("range_slider", 0, kSliderSteps)
      .setRangeSliderValues("range_slider", s.range_lower, s.range_upper)
      .setEnabled("range_slider", !stream && span_.has_value());
  for (int i = 0; i < radioSpec("time_style").count; ++i) {
    wd.setEnabled(radioName("time_style", i), span_.has_value());
  }
  std::string note = "Drop the position and attitude series to set the time range.";
  std::string start_text;
  std::string duration_text;
  std::string end_text;
  if (stream) {
    note = "Streaming dataset: the trajectory follows new data; no time range.";
  } else if (span_) {
    const bool clock = s.time_style == TimeStyle::kClock;
    const auto display = [&](int step) {
      return static_cast<double>(stepToNs(*span_, step)) * 1e-9 + display_offset_s_;
    };
    const double start = display(s.range_lower);
    const double end = display(s.range_upper);
    start_text = formatDisplayTime(start, clock);
    end_text = formatDisplayTime(end, clock);
    duration_text = formatDuration(end - start, clock);
    note = "Only the time where every series has data is available.";
  }
  wd.setText("time_start_label", start_text)
      .setText("time_duration_label", duration_text)
      .setText("time_end_label", end_text)
      .setText("time_note_label", note);

  const bool model = s.vehicle_model != VehicleModel::kNone;
  wd.setVisible("model_size_label", model).setVisible("model_size_edit", model);

  wd.setText("status_label", status_);
  return wd.toJson();
}

bool TrajectoryDialog::onToggled(std::string_view name, bool checked) {
  if (!checked) {
    return false;
  }
  for (const RadioSpec& radio : kRadios) {
    for (int i = 0; i < radio.count; ++i) {
      if (name == radioName(radio.name, i)) {
        const std::string old_default = sizeText(defaultModelSize(settings_.vehicle_model));
        radio.set(settings_, i);
        if (radio.name == "attitude_kind") {
          inputsChanged();
        }
        // An untouched size follows the model's default; a size the user typed is kept.
        if (radio.name == "vehicle_model" && settings_.model_size == old_default) {
          settings_.model_size = sizeText(defaultModelSize(settings_.vehicle_model));
        }
        return true;
      }
    }
  }
  return false;
}

bool TrajectoryDialog::onIndexChanged(std::string_view name, int index) {
  if (name != "world_combo") {
    return false;
  }
  const std::vector<std::string> worlds = worldNames();
  settings_.world_select =
      index > 0 && static_cast<size_t>(index) <= worlds.size() ? worlds[static_cast<size_t>(index) - 1] : std::string();
  return true;
}

bool TrajectoryDialog::onRangeChanged(std::string_view name, int lower, int upper) {
  if (name != "range_slider") {
    return false;
  }
  settings_.range_lower = std::clamp(lower, 0, kSliderSteps);
  settings_.range_upper = std::clamp(upper, 0, kSliderSteps);
  return false;
}

bool TrajectoryDialog::onDroppedItems(std::string_view name, const std::vector<DroppedItem>& items) {
  auto target = dropTarget(name);
  if (!target) {
    return false;
  }
  if (items.empty()) {
    return true;
  }
  if (target->capacity == 0) {
    status_ = "Error: choose an attitude type first";
    return true;
  }
  if (items.size() > target->capacity) {
    status_ = "Error: drop at most " + std::to_string(target->capacity) + " series here";
    return true;
  }
  if (on_refresh_catalog_) {
    on_refresh_catalog_();
  }
  std::vector<FieldRef> refs;
  for (const DroppedItem& item : items) {
    const DatasetFields* dataset = datasetWithId(catalog_, item.data_source_id);
    if (dataset == nullptr) {
      status_ = "Error: cannot tell which dataset '" + item.name + "' belongs to";
      return true;
    }
    if (dataset->field(item.name) == nullptr) {
      status_ = "Error: '" + item.name + "' is not a numeric series";
      return true;
    }
    refs.push_back({dataset->name, item.name});
  }
  // The trajectory name follows the X/Y topic until the user types another one.
  const std::string old_topic = xTopic(settings_, catalog_);
  if (refs.size() == 1) {
    size_t slot = target->index;
    if (target->on_group) {
      FieldRef* end = target->fields + target->capacity;
      FieldRef* empty = std::find_if(target->fields, end, [](const FieldRef& f) { return f.empty(); });
      slot = empty == end ? 0 : static_cast<size_t>(empty - target->fields);
    }
    target->fields[slot] = std::move(refs.front());
  } else {
    std::move(refs.begin(), refs.end(), target->fields);
  }
  const std::string new_topic = xTopic(settings_, catalog_);
  if (!new_topic.empty() && (settings_.name.empty() || settings_.name == old_topic)) {
    settings_.name = new_topic;
  }
  status_.clear();
  inputsChanged();
  return true;
}

bool TrajectoryDialog::onTextChanged(std::string_view name, std::string_view text) {
  for (const TextSpec& spec : kTexts) {
    if (name == spec.widget) {
      settings_.*spec.field = std::string(text);
      return false;
    }
  }
  for (size_t i = 0; i < settings_.origin.size(); ++i) {
    if (name == "origin" + std::to_string(i + 1) + "_edit") {
      settings_.origin[i] = std::string(text);
      return false;
    }
  }
  return false;
}

bool TrajectoryDialog::onClicked(std::string_view name) {
  if (name == "btn_create" && on_create_) {
    on_create_();
    return true;
  }
  return false;
}

bool TrajectoryDialog::onTick() {
  const auto now = std::chrono::steady_clock::now();
  if (now - last_poll_ < std::chrono::seconds(1)) {
    return false;
  }
  last_poll_ = now;
  return on_poll_ && on_poll_();
}

std::string TrajectoryDialog::saveConfig() const {
  return saveSettings(settings_);
}

bool TrajectoryDialog::loadConfig(std::string_view config_json) {
  auto loaded = loadSettings(config_json);
  if (!loaded) {
    return false;
  }
  settings_ = std::move(*loaded);
  return true;
}

bool TrajectoryDialog::setCatalog(Catalog catalog) {
  if (catalog == catalog_) {
    return false;
  }
  catalog_ = std::move(catalog);
  return true;
}

std::optional<TrajectoryDialog::DropTarget> TrajectoryDialog::dropTarget(std::string_view widget) {
  const size_t att_count = settings_.attitudeCount();
  if (widget == "positionGroup") {
    return DropTarget{settings_.pos_fields.data(), kPositionFields, 0, true};
  }
  if (widget == "attitudeGroup") {
    return DropTarget{settings_.att_fields.data(), att_count, 0, true};
  }
  for (size_t i = 0; i < kPositionFields; ++i) {
    if (widget == "pos" + std::to_string(i + 1) + "_edit") {
      return DropTarget{settings_.pos_fields.data(), kPositionFields, i, false};
    }
  }
  for (size_t i = 0; i < kAttitudeFields; ++i) {
    if (widget == "att" + std::to_string(i + 1) + "_edit") {
      return DropTarget{settings_.att_fields.data(), att_count, i, false};
    }
  }
  return std::nullopt;
}

std::vector<std::string> TrajectoryDialog::worldNames() const {
  std::vector<std::string> names;
  if (const DatasetFields* dataset = datasetNamed(catalog_, settings_.pos_fields[0].dataset)) {
    for (const auto& entry : dataset->worlds) {
      names.push_back(entry.first);
    }
  }
  return names;
}

void TrajectoryDialog::inputsChanged() {
  if (on_inputs_changed_) {
    on_inputs_changed_();
  }
}

}  // namespace pj_drone::trajectory
