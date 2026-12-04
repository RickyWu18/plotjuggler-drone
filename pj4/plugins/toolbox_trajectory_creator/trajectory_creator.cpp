#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <limits>
#include <map>
#include <nlohmann/json.hpp>
#include <optional>
#include <pj_base/builtin/frame_transforms_codec.hpp>
#include <pj_base/builtin/plot_markers.hpp>
#include <pj_base/builtin/poses_in_frame_codec.hpp>
#include <pj_base/sdk/arrow.hpp>
#include <pj_base/sdk/object_topic_metadata.hpp>
#include <pj_base/sdk/toolbox_plugin_base.hpp>
#include <pj_plugins/sdk/dialog_plugin_typed.hpp>
#include <pj_plugins/sdk/widget_data.hpp>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "trajectory_builder.hpp"
#include "trajectory_creator_manifest.hpp"
#include "trajectory_creator_ui.hpp"

namespace {

namespace traj = pj_drone::trajectory;

constexpr size_t kPositionFields = 3;
constexpr size_t kAttitudeFields = 4;
constexpr int64_t kNsPerSec = 1'000'000'000;

/// The host names every streaming dataset "[stream] <label>"; the catalog has no stream flag.
constexpr std::string_view kStreamPrefix = "[stream] ";

/// A series dropped on an input field. Stored by dataset name and series path, so a configuration can be restored
/// before the data it refers to is loaded.
struct FieldRef {
  std::string dataset;
  std::string path;

  bool empty() const {
    return path.empty();
  }
};

void to_json(nlohmann::json& j, const FieldRef& f) {
  j = nlohmann::json{{"dataset", f.dataset}, {"path", f.path}};
}

void from_json(const nlohmann::json& j, FieldRef& f) {
  f.dataset = j.at("dataset").get<std::string>();
  f.path = j.at("path").get<std::string>();
}

/// Everything the user chooses. Combo settings hold the index of the matching `traj` enum value.
struct Settings {
  int position_kind = 0;
  int axes = 0;
  int length_unit = 2;  // metres
  std::array<FieldRef, kPositionFields> pos_fields;
  int attitude_kind = 0;
  std::array<FieldRef, kAttitudeFields> att_fields;
  int angle_unit = 0;
  int quat_order = 0;
  int origin_mode = 1;  // Auto
  std::array<std::string, 3> origin;
  std::string start;
  std::string end;
  int vehicle_axes = 0;
  std::string world_frame = "world";
  std::string name;  // also the vehicle frame
};

struct ComboSpec {
  const char* widget;
  const char* json_key;
  std::vector<std::string> items;
  int Settings::* field;
};

const std::vector<ComboSpec> kCombos{
    {"position_kind_combo",
     "position_kind",
     {"Cartesian", "WGS84 (latitude / longitude / altitude)"},
     &Settings::position_kind},
    {"axes_combo", "axes", {"NED (x north, y east, z down)", "ENU (x east, y north, z up)"}, &Settings::axes},
    {"length_unit_combo", "length_unit", {"mm", "cm", "m", "ft"}, &Settings::length_unit},
    {"attitude_kind_combo",
     "attitude_kind",
     {"None", "Heading", "Roll / pitch / yaw (3-2-1)", "Quaternion"},
     &Settings::attitude_kind},
    {"angle_unit_combo", "angle_unit", {"rad", "deg"}, &Settings::angle_unit},
    {"quat_order_combo", "quat_order", {"w, x, y, z", "x, y, z, w"}, &Settings::quat_order},
    {"origin_mode_combo", "origin_mode", {"None", "Auto (first sample)", "Custom"}, &Settings::origin_mode},
    {"vehicle_axes_combo",
     "vehicle_axes",
     {"FRD (forward, right, down)", "FLU (forward, left, up)"},
     &Settings::vehicle_axes},
};

struct TextSpec {
  const char* widget;
  const char* json_key;
  std::string Settings::* field;
};

const std::vector<TextSpec> kTexts{
    {"start_edit", "start", &Settings::start},
    {"end_edit", "end", &Settings::end},
    {"world_frame_edit", "world_frame", &Settings::world_frame},
    {"name_edit", "name", &Settings::name},
};

/// Persisted names: the `tf` topic metadata of every trajectory carries these, so a later trajectory finds the
/// world's anchor and the names already taken in the dataset. Values are strings: hosts keep only string fields.
constexpr std::string_view kNameKey = "pj_drone_trajectory_name";
constexpr std::string_view kWorldKey = "pj_drone_trajectory_world";
constexpr std::string_view kAnchorKindKey = "pj_drone_trajectory_anchor_kind";  // "wgs84" or "ned"
constexpr std::string_view kAnchorKey = "pj_drone_trajectory_anchor";           // "a,b,c"

/// A world's anchor in traj::Result::anchor form.
struct WorldAnchor {
  bool wgs84 = false;
  traj::Vec3 point;

  bool operator==(const WorldAnchor& o) const {
    return wgs84 == o.wgs84 && point.x == o.point.x && point.y == o.point.y && point.z == o.point.z;
  }
};

bool isStream(std::string_view dataset_name) {
  return dataset_name.starts_with(kStreamPrefix);
}

int clampIndex(int value, size_t count) {
  return value >= 0 && static_cast<size_t>(value) < count ? value : 0;
}

std::optional<double> parseDouble(const std::string& text) {
  if (text.empty()) {
    return std::nullopt;
  }
  char* end = nullptr;
  const double v = std::strtod(text.c_str(), &end);
  if (end != text.c_str() + text.size() || !std::isfinite(v)) {
    return std::nullopt;
  }
  return v;
}

std::string topicBase(const Settings& s) {
  return "_trajectory/" + s.name + "/";
}

std::string formatAnchor(const traj::Vec3& p) {
  char buf[96];
  std::snprintf(buf, sizeof(buf), "%.17g,%.17g,%.17g", p.x, p.y, p.z);
  return buf;
}

std::optional<traj::Vec3> parseAnchor(const std::string& text) {
  std::array<double, 3> v{};
  size_t begin = 0;
  for (size_t i = 0; i < 3; ++i) {
    const size_t end = i < 2 ? text.find(',', begin) : text.size();
    if (end == std::string::npos) {
      return std::nullopt;
    }
    const auto value = parseDouble(text.substr(begin, end - begin));
    if (!value) {
      return std::nullopt;
    }
    v[i] = *value;
    begin = end + 1;
  }
  return traj::Vec3{v[0], v[1], v[2]};
}

/// A dataset, its numeric fields and the trajectories already on it. `paths[i]` is "topic/field", `topics[i]` its
/// topic and `handles[i]` its catalog handle.
struct DatasetFields {
  std::string name;
  PJ::DatasetId id = 0;
  PJ::sdk::DataSourceHandle source{};
  std::vector<std::string> paths;
  std::vector<std::string> topics;
  std::vector<PJ::sdk::FieldHandle> handles;
  std::map<std::string, WorldAnchor> worlds;
  std::set<std::string> trajectories;

  bool operator==(const DatasetFields& other) const {
    return name == other.name && id == other.id && paths == other.paths && worlds == other.worlds &&
           trajectories == other.trajectories;
  }

  const std::string* topicOf(const std::string& path) const {
    const auto it = std::find(paths.begin(), paths.end(), path);
    return it == paths.end() ? nullptr : &topics[static_cast<size_t>(it - paths.begin())];
  }

  const WorldAnchor* world(const std::string& world_name) const {
    const auto it = worlds.find(world_name);
    return it == worlds.end() ? nullptr : &it->second;
  }
};

/// Reads a trajectory's names and anchor from its `tf` topic metadata; nullopt for any other topic.
struct TrajectoryRecord {
  std::string name;
  std::string world;
  WorldAnchor anchor;
};

std::optional<TrajectoryRecord> parseTrajectoryRecord(std::string_view metadata_json) {
  const auto j = nlohmann::json::parse(metadata_json, nullptr, false);
  if (j.is_discarded() || !j.is_object()) {
    return std::nullopt;
  }
  const auto text = [&](std::string_view key) -> std::optional<std::string> {
    const auto it = j.find(std::string(key));
    if (it == j.end() || !it->is_string()) {
      return std::nullopt;
    }
    return it->get<std::string>();
  };
  const auto name = text(kNameKey);
  const auto world = text(kWorldKey);
  const auto kind = text(kAnchorKindKey);
  const auto anchor = text(kAnchorKey);
  if (!name || !world || !kind || !anchor) {
    return std::nullopt;
  }
  const auto point = parseAnchor(*anchor);
  if (!point || (*kind != "wgs84" && *kind != "ned")) {
    return std::nullopt;
  }
  return TrajectoryRecord{*name, *world, {*kind == "wgs84", *point}};
}

bool isNumericType(PJ::PrimitiveType type) {
  return type != PJ::PrimitiveType::kBool && type != PJ::PrimitiveType::kString &&
         type != PJ::PrimitiveType::kUnspecified;
}

bool isValidRow(const ArrowArray& column, int64_t row) {
  if (column.buffers[0] == nullptr) {
    return true;  // no validity bitmap: every row is valid
  }
  const auto* bits = static_cast<const uint8_t*>(column.buffers[0]);
  const int64_t bit = row + column.offset;
  return ((bits[bit >> 3] >> (bit & 7)) & 1) != 0;
}

template <typename T>
void appendColumn(const ArrowArray& stamps, const ArrowArray& column, traj::Series& out) {
  const auto* ts = static_cast<const int64_t*>(stamps.buffers[1]) + stamps.offset;
  const auto* values = static_cast<const T*>(column.buffers[1]) + column.offset;
  for (int64_t i = 0; i < column.length; ++i) {
    const double v = static_cast<double>(values[i]);
    if (isValidRow(column, i) && std::isfinite(v)) {
      out.t.push_back(ts[i]);
      out.v.push_back(v);
    }
  }
}

/// Decodes the [timestamp, value] Arrow table of a series, dropping nulls and non-finite values. Reads the Arrow
/// buffers directly because the validity bitmap is not exposed by older SDK views.
std::optional<traj::Series> toSeries(const ArrowSchema& schema, const ArrowArray& array) {
  if (schema.n_children < 2 || array.n_children < 2 || array.children[0] == nullptr || array.children[1] == nullptr ||
      schema.children[1] == nullptr || schema.children[1]->format == nullptr) {
    return std::nullopt;
  }
  const ArrowArray& stamps = *array.children[0];
  const ArrowArray& column = *array.children[1];
  if (stamps.n_buffers < 2 || column.n_buffers < 2 || stamps.buffers[1] == nullptr || column.buffers[1] == nullptr ||
      stamps.length != column.length) {
    return std::nullopt;
  }
  traj::Series out;
  out.t.reserve(static_cast<size_t>(column.length));
  out.v.reserve(static_cast<size_t>(column.length));
  const std::string_view format = schema.children[1]->format;
  if (format == "g") {
    appendColumn<double>(stamps, column, out);
  } else if (format == "f") {
    appendColumn<float>(stamps, column, out);
  } else if (format == "c") {
    appendColumn<int8_t>(stamps, column, out);
  } else if (format == "s") {
    appendColumn<int16_t>(stamps, column, out);
  } else if (format == "i") {
    appendColumn<int32_t>(stamps, column, out);
  } else if (format == "l") {
    appendColumn<int64_t>(stamps, column, out);
  } else if (format == "C") {
    appendColumn<uint8_t>(stamps, column, out);
  } else if (format == "S") {
    appendColumn<uint16_t>(stamps, column, out);
  } else if (format == "I") {
    appendColumn<uint32_t>(stamps, column, out);
  } else if (format == "L") {
    appendColumn<uint64_t>(stamps, column, out);
  } else {
    return std::nullopt;
  }
  return out;
}

/// Holds a dataset-scoped ingest context open for the duration of a write. Releasing is idempotent.
class DatasetIngestScope {
 public:
  DatasetIngestScope(const PJ::ToolboxRuntimeHostView& host, PJ::DatasetId dataset)
      : host_(host), dataset_(dataset), open_(host.createDatasetIngest(dataset).has_value()) {}
  ~DatasetIngestScope() {
    release();
  }
  DatasetIngestScope(const DatasetIngestScope&) = delete;
  DatasetIngestScope& operator=(const DatasetIngestScope&) = delete;

  void release() {
    if (open_) {
      open_ = false;
      (void)host_.releaseDatasetIngest(dataset_);
    }
  }

 private:
  const PJ::ToolboxRuntimeHostView& host_;
  PJ::DatasetId dataset_;
  bool open_;
};

class TrajectoryDialog : public PJ::DialogPluginTyped {
 public:
  std::string manifest() const override {
    return kTrajectoryCreatorManifest;
  }

  std::string ui_content() const override {
    return kTrajectoryCreatorUi;
  }

  std::string widget_data() override {
    PJ::WidgetData wd;
    const bool wgs84 = settings_.position_kind == 1;
    const size_t att_count = attitudeFieldCount();
    const auto att_kind = static_cast<traj::AttitudeKind>(settings_.attitude_kind);

    for (const auto& combo : kCombos) {
      wd.setItems(combo.widget, combo.items).setCurrentIndex(combo.widget, settings_.*combo.field);
    }
    for (const auto& text : kTexts) {
      wd.setText(text.widget, settings_.*text.field);
    }

    for (const char* name : {"axes_label", "axes_combo", "length_unit_label", "length_unit_combo"}) {
      wd.setVisible(name, !wgs84);
    }
    const auto pos_labels = wgs84 ? std::array<const char*, 3>{"Latitude (deg)", "Longitude (deg)", "Altitude (m)"}
                                  : std::array<const char*, 3>{"X", "Y", "Z"};
    for (size_t i = 0; i < kPositionFields; ++i) {
      const std::string base = "pos" + std::to_string(i + 1);
      wd.setText(base + "_label", pos_labels[i]);
      setFieldEdit(wd, base + "_edit", settings_.pos_fields[i]);
    }

    const auto att_labels = attitudeLabels();
    for (size_t i = 0; i < kAttitudeFields; ++i) {
      const std::string base = "att" + std::to_string(i + 1);
      const bool shown = i < att_count;
      wd.setVisible(base + "_label", shown).setVisible(base + "_edit", shown);
      if (shown) {
        wd.setText(base + "_label", att_labels[i]);
      }
      setFieldEdit(wd, base + "_edit", settings_.att_fields[i]);
    }
    const bool angles = att_kind == traj::AttitudeKind::kHeading || att_kind == traj::AttitudeKind::kRpy;
    wd.setVisible("angle_unit_label", angles).setVisible("angle_unit_combo", angles);
    const bool quat = att_kind == traj::AttitudeKind::kQuaternion;
    wd.setVisible("quat_order_label", quat).setVisible("quat_order_combo", quat);

    const WorldAnchor* existing = existingWorld();
    wd.setVisible("origin_mode_label", existing == nullptr).setVisible("origin_mode_combo", existing == nullptr);
    if (existing != nullptr) {
      const auto& p = existing->point;
      wd.setText(
          "anchor_label", "World '" + settings_.world_frame + "' exists in this dataset; its anchor is used: " +
                              (existing->wgs84 ? "latitude " + std::to_string(p.x) + ", longitude " +
                                                     std::to_string(p.y) + ", altitude " + std::to_string(p.z)
                                               : "NED " + std::to_string(p.x) + ", " + std::to_string(p.y) + ", " +
                                                     std::to_string(p.z) + " m"));
    } else {
      wd.setText("anchor_label", "New world: its anchor comes from this trajectory.");
    }
    const bool custom_origin = existing == nullptr && settings_.origin_mode == 2;
    const auto origin_labels =
        wgs84 ? pos_labels
              : std::array<const char*, 3>{
                    "X (input axes and unit)", "Y (input axes and unit)", "Z (input axes and unit)"};
    for (size_t i = 0; i < 3; ++i) {
      const std::string base = "origin" + std::to_string(i + 1);
      wd.setVisible(base + "_label", custom_origin).setVisible(base + "_edit", custom_origin);
      wd.setText(base + "_label", origin_labels[i]).setText(base + "_edit", settings_.origin[i]);
    }

    const bool stream = isStream(settings_.pos_fields[0].dataset);
    wd.setEnabled("start_edit", !stream).setEnabled("end_edit", !stream);
    wd.setText(
        "time_note_label", stream ? "Streaming dataset: the trajectory follows new data; no time range."
                                  : "Seconds on the PlotJuggler time axis. Empty = no limit.");

    wd.setText(
        "topics_label", settings_.name.empty()
                            ? "Topics: enter a trajectory name"
                            : "Topics: " + topicBase(settings_) + "tf, " + topicBase(settings_) + "pose");
    wd.setText("status_label", status_);
    return wd.toJson();
  }

  bool onIndexChanged(std::string_view name, int index) override {
    for (const auto& combo : kCombos) {
      if (name == combo.widget) {
        settings_.*combo.field = clampIndex(index, combo.items.size());
        return true;
      }
    }
    return false;
  }

  /// One series per field: the dropped series replaces what the field held.
  bool onDroppedItems(std::string_view name, const std::vector<DroppedItem>& items) override {
    FieldRef* field = fieldFor(name);
    if (field == nullptr) {
      return false;
    }
    if (items.size() != 1) {
      status_ = "Error: drop one series per field";
      return true;
    }
    if (on_poll_) {
      on_poll_();
    }
    const DroppedItem& item = items.front();
    const DatasetFields* dataset = datasetById(item.data_source_id);
    if (dataset == nullptr) {
      status_ = "Error: cannot tell which dataset '" + item.name + "' belongs to";
      return true;
    }
    if (std::find(dataset->paths.begin(), dataset->paths.end(), item.name) == dataset->paths.end()) {
      status_ = "Error: '" + item.name + "' is not a numeric series";
      return true;
    }
    *field = {dataset->name, item.name};
    status_.clear();
    return true;
  }

  bool onTextChanged(std::string_view name, std::string_view text) override {
    for (const auto& spec : kTexts) {
      if (name == spec.widget) {
        settings_.*spec.field = std::string(text);
        // Refresh the topic preview and the world's anchor.
        return spec.field == &Settings::name || spec.field == &Settings::world_frame;
      }
    }
    for (size_t i = 0; i < 3; ++i) {
      if (name == "origin" + std::to_string(i + 1) + "_edit") {
        settings_.origin[i] = std::string(text);
        return false;
      }
    }
    return false;
  }

  bool onClicked(std::string_view name) override {
    if (name == "btn_create" && on_create_) {
      on_create_();
      return true;
    }
    return false;
  }

  /// The host does not say when data is loaded under an open panel, so the panel polls the catalog.
  bool onTick() override {
    const auto now = std::chrono::steady_clock::now();
    if (now - last_poll_ < std::chrono::seconds(1)) {
      return false;
    }
    last_poll_ = now;
    return on_poll_ && on_poll_();
  }

  std::string saveConfig() const override {
    nlohmann::json j;
    for (const auto& combo : kCombos) {
      j[combo.json_key] = settings_.*combo.field;
    }
    for (const auto& text : kTexts) {
      j[text.json_key] = settings_.*text.field;
    }
    j["pos_fields"] = settings_.pos_fields;
    j["att_fields"] = settings_.att_fields;
    j["origin"] = settings_.origin;
    return j.dump();
  }

  bool loadConfig(std::string_view config_json) override {
    const auto j = nlohmann::json::parse(config_json, nullptr, false);
    if (j.is_discarded() || !j.is_object()) {
      return false;
    }
    try {
      Settings s;
      for (const auto& combo : kCombos) {
        s.*combo.field = clampIndex(j.value(combo.json_key, s.*combo.field), combo.items.size());
      }
      for (const auto& text : kTexts) {
        s.*text.field = j.value(text.json_key, s.*text.field);
      }
      s.pos_fields = j.value("pos_fields", s.pos_fields);
      s.att_fields = j.value("att_fields", s.att_fields);
      s.origin = j.value("origin", s.origin);
      settings_ = std::move(s);
    } catch (const nlohmann::json::exception&) {
      return false;
    }
    return true;
  }

  const Settings& settings() const {
    return settings_;
  }

  const DatasetFields* datasetByName(const std::string& name) const {
    const auto it =
        std::find_if(datasets_.begin(), datasets_.end(), [&](const DatasetFields& d) { return d.name == name; });
    return it == datasets_.end() ? nullptr : &*it;
  }

  const DatasetFields* datasetById(PJ::DatasetId id) const {
    const auto it =
        std::find_if(datasets_.begin(), datasets_.end(), [&](const DatasetFields& d) { return d.id == id; });
    return it == datasets_.end() ? nullptr : &*it;
  }

  size_t attitudeFieldCount() const {
    return traj::attitudeSeriesCount(static_cast<traj::AttitudeKind>(settings_.attitude_kind));
  }

  /// True when the catalog differs from the last one.
  bool setCatalog(std::vector<DatasetFields> datasets) {
    if (datasets == datasets_) {
      return false;
    }
    datasets_ = std::move(datasets);
    return true;
  }

  void setStatus(std::string text) {
    status_ = std::move(text);
  }

  void setOnCreate(std::function<void()> cb) {
    on_create_ = std::move(cb);
  }

  void setOnPoll(std::function<bool()> cb) {
    on_poll_ = std::move(cb);
  }

 private:
  /// The anchor of the chosen world in the position series' dataset, when that world already exists.
  const WorldAnchor* existingWorld() const {
    const DatasetFields* dataset = datasetByName(settings_.pos_fields[0].dataset);
    return dataset == nullptr ? nullptr : dataset->world(settings_.world_frame);
  }

  FieldRef* fieldFor(std::string_view widget) {
    for (size_t i = 0; i < kPositionFields; ++i) {
      if (widget == "pos" + std::to_string(i + 1) + "_edit") {
        return &settings_.pos_fields[i];
      }
    }
    for (size_t i = 0; i < kAttitudeFields; ++i) {
      if (widget == "att" + std::to_string(i + 1) + "_edit") {
        return &settings_.att_fields[i];
      }
    }
    return nullptr;
  }

  static void setFieldEdit(PJ::WidgetData& wd, const std::string& name, const FieldRef& field) {
    wd.setDropTarget(name).setText(name, field.empty() ? "" : field.dataset + ":" + field.path);
  }

  std::array<std::string, 4> attitudeLabels() const {
    switch (static_cast<traj::AttitudeKind>(settings_.attitude_kind)) {
      case traj::AttitudeKind::kHeading:
        return {"Heading (from north, clockwise)", "", "", ""};
      case traj::AttitudeKind::kRpy:
        return {"Roll", "Pitch", "Yaw"};
      case traj::AttitudeKind::kQuaternion:
        return settings_.quat_order == 0 ? std::array<std::string, 4>{"q w", "q x", "q y", "q z"}
                                         : std::array<std::string, 4>{"q x", "q y", "q z", "q w"};
      case traj::AttitudeKind::kNone:
        break;
    }
    return {};
  }

  Settings settings_;
  std::vector<DatasetFields> datasets_;
  std::string status_;
  std::function<void()> on_create_;
  std::function<bool()> on_poll_;
  std::chrono::steady_clock::time_point last_poll_{};
};

/// A trajectory on a streaming dataset: extended with every new sample until the dataset goes away.
/// The origin and the timeline source are pinned at creation, so later samples line up with earlier ones.
struct LiveTrajectory {
  PJ::DatasetId dataset = 0;
  std::array<std::string, kPositionFields> pos_fields;
  std::array<std::string, kAttitudeFields> att_fields;
  traj::Config config;
  PJ::sdk::ObjectTopicHandle tf_topic{};
  PJ::sdk::ObjectTopicHandle pose_topic{};
  std::string world_frame;
  std::string vehicle_frame;
  int64_t last_ts_ns = 0;
};

class TrajectoryCreator : public PJ::ToolboxPluginBase {
 public:
  uint64_t capabilities() const override {
    return PJ::kToolboxCapabilityHasDialog | PJ::kToolboxCapabilityNonModalDialog;
  }

  PJ_borrowed_dialog_t getDialog() override {
    if (!callbacks_wired_) {
      dialog_.setOnCreate([this]() { create(); });
      dialog_.setOnPoll([this]() { return refreshCatalog(); });
      callbacks_wired_ = true;
    }
    refreshCatalog();
    return PJ::borrowDialog(dialog_);
  }

  PJ::Status bind(PJ::sdk::ServiceRegistry services) override {
    auto status = ToolboxPluginBase::bind(services);
    if (status) {
      refreshCatalog();
    }
    return status;
  }

  std::string saveConfig() const override {
    return dialog_.saveConfig();
  }

  PJ::Status loadConfig(std::string_view config_json) override {
    if (!dialog_.loadConfig(config_json)) {
      return PJ::unexpected("Invalid Trajectory Creator configuration");
    }
    return PJ::okStatus();
  }

  void onDataChanged() override {
    refreshCatalog();
    extendLiveTrajectories();
  }

 private:
  bool refreshCatalog() {
    if (!toolboxHostBound()) {
      return false;
    }
    auto catalog = toolboxHost().catalogSnapshotV2();
    if (!catalog) {
      return false;
    }
    std::vector<DatasetFields> datasets;
    const auto topics = catalog->topics();
    const auto fields = catalog->fields();
    for (const auto& source : catalog->dataSources()) {
      DatasetFields d;
      d.name = std::string(PJ::sdk::toStringView(source.name));
      d.id = source.handle.id;
      d.source = source.handle;
      for (uint32_t t = 0; t < source.topic_count; ++t) {
        const auto& topic = topics[source.first_topic + t];
        const std::string topic_name(PJ::sdk::toStringView(topic.name));
        for (uint32_t f = 0; f < topic.field_count; ++f) {
          const auto& field = fields[topic.first_field + f];
          if (isNumericType(PJ::sdk::fromAbiType(field.type))) {
            // The name the host gives a dropped series.
            d.paths.push_back(PJ::sdk::markerSeriesKey(topic_name, PJ::sdk::toStringView(field.name)));
            d.topics.push_back(topic_name);
            d.handles.push_back(field.handle);
          }
        }
      }
      datasets.push_back(std::move(d));
    }
    for (const auto& object_topic : catalog->objectTopics()) {
      const auto record = parseTrajectoryRecord(PJ::sdk::toStringView(object_topic.metadata_json));
      const auto it = std::find_if(
          datasets.begin(), datasets.end(), [&](const DatasetFields& d) { return d.id == object_topic.source.id; });
      if (record && it != datasets.end()) {
        it->trajectories.insert(record->name);
        it->worlds.emplace(record->world, record->anchor);  // every trajectory of a world carries the same anchor
      }
    }
    return dialog_.setCatalog(std::move(datasets));
  }

  void fail(const std::string& message) {
    dialog_.setStatus("Error: " + message);
    if (runtimeHostBound()) {
      runtimeHost().reportMessage(PJ::ToolboxMessageLevel::kError, "Trajectory Creator: " + message);
    }
  }

  PJ::Expected<traj::Series> readField(const DatasetFields& dataset, const std::string& path) {
    const auto it = std::find(dataset.paths.begin(), dataset.paths.end(), path);
    if (it == dataset.paths.end()) {
      return PJ::unexpected("series '" + path + "' is not in dataset '" + dataset.name + "'");
    }
    PJ::sdk::ArrowSchemaHolder schema;
    PJ::sdk::ArrowArrayHolder array;
    const auto read = toolboxHost().readSeriesArrow(
        dataset.handles[static_cast<size_t>(it - dataset.paths.begin())], schema.out(), array.out());
    if (!read) {
      return PJ::unexpected("cannot read '" + path + "': " + read.error());
    }
    auto series = toSeries(*schema.get(), *array.get());
    if (!series || series->t.empty()) {
      return PJ::unexpected("series '" + path + "' has no numeric samples");
    }
    return std::move(*series);
  }

  /// Every series comes from `dataset`.
  PJ::Expected<traj::Inputs> readInputs(
      const DatasetFields& dataset, const std::array<std::string, kPositionFields>& pos_fields,
      const std::array<std::string, kAttitudeFields>& att_fields, size_t att_count) {
    traj::Inputs inputs;
    for (size_t i = 0; i < kPositionFields; ++i) {
      auto series = readField(dataset, pos_fields[i]);
      if (!series) {
        return PJ::unexpected(series.error());
      }
      inputs.pos[i] = std::move(*series);
    }
    for (size_t i = 0; i < att_count; ++i) {
      auto series = readField(dataset, att_fields[i]);
      if (!series) {
        return PJ::unexpected(series.error());
      }
      inputs.att[i] = std::move(*series);
    }
    return inputs;
  }

  PJ::Expected<traj::Config> configFrom(
      const Settings& s, const DatasetFields& dataset, const traj::Inputs& inputs, bool stream) {
    traj::Config c;
    c.position_kind = static_cast<traj::PositionKind>(s.position_kind);
    c.axes = static_cast<traj::WorldAxes>(s.axes);
    c.length_unit = static_cast<traj::LengthUnit>(s.length_unit);
    c.attitude_kind = static_cast<traj::AttitudeKind>(s.attitude_kind);
    c.angle_unit = static_cast<traj::AngleUnit>(s.angle_unit);
    c.quat_order = static_cast<traj::QuatOrder>(s.quat_order);
    c.origin_mode = static_cast<traj::OriginMode>(s.origin_mode);
    c.vehicle_frame = static_cast<traj::VehicleFrame>(s.vehicle_axes);
    if (c.origin_mode == traj::OriginMode::kCustom) {
      std::array<double, 3> o{};
      for (size_t i = 0; i < 3; ++i) {
        const auto v = parseDouble(s.origin[i]);
        if (!v) {
          return PJ::unexpected(std::string("the custom origin needs three numbers"));
        }
        o[i] = *v;
      }
      if (c.position_kind == traj::PositionKind::kWgs84 && (std::abs(o[0]) > 90.0 || std::abs(o[1]) > 180.0)) {
        return PJ::unexpected(
            std::string(
                "the custom origin needs a latitude in [-90, 90] and a longitude in "
                "[-180, 180]"));
      }
      c.custom_origin = {o[0], o[1], o[2]};
    }
    if (stream) {
      return c;
    }
    if (s.start.empty() && s.end.empty()) {
      return c;
    }
    // Start and end are display-axis seconds (what the timeline shows). The display axis is the absolute time shifted
    // by the dataset's display offset, so one reference sample converted by the host gives the shift.
    const auto playback = services().get<PJ::sdk::PlaybackHostService>();
    if (!playback) {
      return PJ::unexpected(std::string("the host offers no time-axis conversion; leave start and end empty"));
    }
    const int64_t ref_ns = inputs.pos[0].t.front();
    const auto ref_s = playback->toDisplayTimeForSource(dataset.source, ref_ns);
    if (!ref_s) {
      return PJ::unexpected("cannot convert the time range: " + ref_s.error());
    }
    for (const auto& [text, out] : {std::pair{&s.start, &c.start_ns}, std::pair{&s.end, &c.end_ns}}) {
      if (text->empty()) {
        continue;
      }
      const auto seconds = parseDouble(*text);
      if (!seconds) {
        return PJ::unexpected(std::string("the start and end times must be numbers (seconds) or empty"));
      }
      *out = ref_ns + static_cast<int64_t>(std::llround((*seconds - *ref_s) * static_cast<double>(kNsPerSec)));
    }
    return c;
  }

  /// A topic name must be new: the host returns the existing topic for a repeated name, and a second pass of poses
  /// would interleave with the first on the same TF edge.
  PJ::Status checkTopicIsNew(const DatasetFields& dataset, const std::string& topic) {
    const auto key = std::make_pair(dataset.id, topic);
    const auto* reader = objectReadHost();
    const bool in_host = reader != nullptr && reader->lookupTopicOnDataset(dataset.id, topic).has_value();
    if (in_host || created_.count(key) != 0) {
      return PJ::unexpected("topic '" + topic + "' already exists in this dataset; pick another trajectory name");
    }
    return PJ::okStatus();
  }

  /// Writes the samples after `after_ns` to both topics. Returns how many were written.
  PJ::Expected<size_t> publish(
      const LiveTrajectory& live, const std::vector<traj::Sample>& samples, std::optional<int64_t> after_ns) {
    auto& host = toolboxHost();
    size_t written = 0;
    for (const traj::Sample& sample : samples) {
      if (after_ns && sample.ts_ns <= *after_ns) {
        continue;
      }
      PJ::sdk::FrameTransforms tfs;
      PJ::sdk::FrameTransform& tf = tfs.transforms.emplace_back();
      tf.timestamp_ns = sample.ts_ns;
      tf.parent_frame_id = live.world_frame;
      tf.child_frame_id = live.vehicle_frame;
      tf.translation = {sample.position.x, sample.position.y, sample.position.z};
      tf.rotation = {sample.orientation.x, sample.orientation.y, sample.orientation.z, sample.orientation.w};
      const std::vector<uint8_t> tf_bytes = PJ::serializeFrameTransforms(tfs);
      if (auto pushed = host.pushOwnedObject(
              live.tf_topic, sample.ts_ns, PJ::Span<const uint8_t>(tf_bytes.data(), tf_bytes.size()));
          !pushed) {
        return PJ::unexpected("cannot write TF: " + pushed.error());
      }

      PJ::sdk::PosesInFrame poses;
      poses.timestamp_ns = sample.ts_ns;
      poses.frame_id = live.world_frame;
      PJ::sdk::Pose& pose = poses.poses.emplace_back();
      pose.position = {sample.position.x, sample.position.y, sample.position.z};
      pose.orientation = {sample.orientation.x, sample.orientation.y, sample.orientation.z, sample.orientation.w};
      const std::vector<uint8_t> pose_bytes = PJ::serializePosesInFrame(poses);
      if (auto pushed = host.pushOwnedObject(
              live.pose_topic, sample.ts_ns, PJ::Span<const uint8_t>(pose_bytes.data(), pose_bytes.size()));
          !pushed) {
        return PJ::unexpected("cannot write pose: " + pushed.error());
      }
      ++written;
    }
    return written;
  }

  void create() {
    if (!toolboxHostBound() || !runtimeHostBound()) {
      fail("host services are not bound");
      return;
    }
    refreshCatalog();
    const Settings& s = dialog_.settings();
    const size_t att_count = dialog_.attitudeFieldCount();
    std::vector<const FieldRef*> used;
    for (const auto& f : s.pos_fields) {
      used.push_back(&f);
    }
    for (size_t i = 0; i < att_count; ++i) {
      used.push_back(&s.att_fields[i]);
    }
    if (std::any_of(used.begin(), used.end(), [](const FieldRef* f) { return f->empty(); })) {
      fail("drop a series on every position and attitude field");
      return;
    }
    if (std::any_of(used.begin(), used.end(), [&](const FieldRef* f) { return f->dataset != used.front()->dataset; })) {
      fail("position and attitude series must come from the same dataset");
      return;
    }
    const DatasetFields* dataset = dialog_.datasetByName(used.front()->dataset);
    if (dataset == nullptr) {
      fail("dataset '" + used.front()->dataset + "' is not loaded");
      return;
    }
    if (s.name.empty() || s.world_frame.empty()) {
      fail("the trajectory name and the world name must not be empty");
      return;
    }
    // The trajectory name is also its vehicle frame, so it must not be a world frame.
    if (s.name == s.world_frame || dataset->world(s.name) != nullptr) {
      fail("'" + s.name + "' is a world in this dataset; pick another trajectory name");
      return;
    }
    if (dataset->trajectories.count(s.world_frame) != 0) {
      fail("'" + s.world_frame + "' is a trajectory in this dataset; pick another world name");
      return;
    }
    // The two horizontal components are one measurement and share its timestamps.
    const std::string* x_topic = dataset->topicOf(s.pos_fields[0].path);
    const std::string* y_topic = dataset->topicOf(s.pos_fields[1].path);
    if (x_topic == nullptr || y_topic == nullptr || *x_topic != *y_topic) {
      fail(
          s.position_kind == 1 ? "latitude and longitude must come from the same topic"
                               : "x and y must come from the same topic");
      return;
    }
    const bool wgs84 = s.position_kind == 1;
    const WorldAnchor* existing = dataset->world(s.world_frame);
    if (existing != nullptr && existing->wgs84 != wgs84) {
      fail(
          "world '" + s.world_frame + "' is anchored in " + (existing->wgs84 ? "WGS84" : "Cartesian") +
          " coordinates; use the same position type or another world name");
      return;
    }
    const bool stream = isStream(dataset->name);
    std::array<std::string, kPositionFields> pos_paths;
    std::array<std::string, kAttitudeFields> att_paths;
    for (size_t i = 0; i < kPositionFields; ++i) {
      pos_paths[i] = s.pos_fields[i].path;
    }
    for (size_t i = 0; i < att_count; ++i) {
      att_paths[i] = s.att_fields[i].path;
    }
    auto inputs = readInputs(*dataset, pos_paths, att_paths, att_count);
    if (!inputs) {
      fail(inputs.error());
      return;
    }
    auto config = configFrom(s, *dataset, *inputs, stream);
    if (!config) {
      fail(config.error());
      return;
    }
    if (existing != nullptr) {
      config->anchor = existing->point;
    }
    const traj::Result built = traj::buildTrajectory(*config, *inputs);
    if (!built.error.empty()) {
      fail(built.error);
      return;
    }

    const std::string tf_name = topicBase(s) + "tf";
    const std::string pose_name = topicBase(s) + "pose";
    for (const std::string* name : {&tf_name, &pose_name}) {
      if (auto fresh = checkTopicIsNew(*dataset, *name); !fresh) {
        fail(fresh.error());
        return;
      }
    }

    auto& host = toolboxHost();
    // The host feeds a dataset's TF buffer only for datasets reported by notifyDataChanged(), and it reports a
    // dataset only when an ingest context was created or released on it since the last notify. Without this, the
    // topic exists but the 3D scene never reads it. The context is released after the writes, before the notify.
    DatasetIngestScope ingest(runtimeHost(), dataset->id);
    // The anchor is written once, at registration: the host has no call to change a topic's metadata later.
    PJ::sdk::ObjectTopicMetadataBuilder record;
    record.string(kNameKey, s.name)
        .string(kWorldKey, s.world_frame)
        .string(kAnchorKindKey, wgs84 ? "wgs84" : "ned")
        .string(kAnchorKey, formatAnchor(built.anchor));
    auto tf_topic = host.registerObjectTopicOnDataset(
        dataset->id, tf_name, PJ::sdk::BuiltinObjectType::kFrameTransforms, std::move(record));
    if (!tf_topic) {
      fail("cannot create topic '" + tf_name + "': " + tf_topic.error());
      return;
    }
    auto pose_topic =
        host.registerObjectTopicOnDataset(dataset->id, pose_name, PJ::sdk::BuiltinObjectType::kPosesInFrame);
    if (!pose_topic) {
      fail("cannot create topic '" + pose_name + "': " + pose_topic.error());
      return;
    }
    created_.insert({dataset->id, tf_name});
    created_.insert({dataset->id, pose_name});

    LiveTrajectory live;
    live.dataset = dataset->id;
    live.pos_fields = pos_paths;
    live.att_fields = att_paths;
    live.config = *config;
    live.config.anchor = built.anchor;
    live.config.timeline = built.timeline;
    live.tf_topic = *tf_topic;
    live.pose_topic = *pose_topic;
    live.world_frame = s.world_frame;
    live.vehicle_frame = s.name;
    live.last_ts_ns = built.samples.back().ts_ns;

    const auto written = publish(live, built.samples, std::nullopt);
    if (!written) {
      fail(written.error());
      return;
    }
    ingest.release();
    runtimeHost().notifyDataChanged();
    if (stream) {
      live_.push_back(std::move(live));
    }

    std::string message = "Created " + std::to_string(*written) + " poses '" + s.world_frame + "' -> '" + s.name +
                          "' in " + tf_name + " and " + pose_name + " of '" + dataset->name + "'";
    if (built.skipped != 0) {
      message += " (" + std::to_string(built.skipped) + " invalid quaternions skipped)";
    }
    message += (existing != nullptr ? ". Anchor of world '" : ". New world '") + s.world_frame + "', anchor " +
               (wgs84 ? "(lat, lon, alt) " : "(NED m) ") + std::to_string(built.anchor.x) + ", " +
               std::to_string(built.anchor.y) + ", " + std::to_string(built.anchor.z);
    if (stream) {
      message += ". Following the stream.";
    }
    dialog_.setStatus(message);
    runtimeHost().reportMessage(PJ::ToolboxMessageLevel::kInfo, "Trajectory Creator: " + message);
  }

  void extendLiveTrajectories() {
    if (extending_ || live_.empty() || !toolboxHostBound() || !runtimeHostBound()) {
      return;
    }
    extending_ = true;
    bool wrote = false;
    for (auto it = live_.begin(); it != live_.end();) {
      const DatasetFields* dataset = dialog_.datasetById(it->dataset);
      if (dataset == nullptr) {
        it = live_.erase(it);
        continue;
      }
      auto inputs =
          readInputs(*dataset, it->pos_fields, it->att_fields, traj::attitudeSeriesCount(it->config.attitude_kind));
      if (!inputs) {
        ++it;
        continue;
      }
      const traj::Result built = traj::buildTrajectory(it->config, *inputs);
      if (!built.error.empty() || built.samples.empty() || built.samples.back().ts_ns <= it->last_ts_ns) {
        ++it;
        continue;
      }
      DatasetIngestScope ingest(runtimeHost(), it->dataset);
      const auto written = publish(*it, built.samples, it->last_ts_ns);
      ingest.release();
      if (!written) {
        fail(written.error());
        it = live_.erase(it);
        continue;
      }
      it->last_ts_ns = built.samples.back().ts_ns;
      wrote = wrote || *written != 0;
      ++it;
    }
    if (wrote) {
      runtimeHost().notifyDataChanged();
    }
    extending_ = false;
  }

  TrajectoryDialog dialog_;
  std::set<std::pair<PJ::DatasetId, std::string>> created_;
  std::vector<LiveTrajectory> live_;
  bool callbacks_wired_ = false;
  bool extending_ = false;
};

}  // namespace

PJ_TOOLBOX_PLUGIN(TrajectoryCreator, kTrajectoryCreatorManifest)
PJ_DIALOG_PLUGIN(TrajectoryDialog, kTrajectoryCreatorManifest)
