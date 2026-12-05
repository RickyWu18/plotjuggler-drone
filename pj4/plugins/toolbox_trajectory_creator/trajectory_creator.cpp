#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <pj_base/builtin/frame_transforms_codec.hpp>
#include <pj_base/builtin/plot_markers.hpp>
#include <pj_base/builtin/scene_entities_codec.hpp>
#include <pj_base/sdk/object_topic_metadata.hpp>
#include <pj_base/sdk/toolbox_plugin_base.hpp>
#include <pj_plugins/sdk/dialog_plugin_typed.hpp>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "catalog.hpp"
#include "trajectory_creator_manifest.hpp"
#include "trajectory_dialog.hpp"

namespace {

namespace traj = pj_drone::trajectory;

bool isNumericType(PJ::PrimitiveType type) {
  return type != PJ::PrimitiveType::kBool && type != PJ::PrimitiveType::kString &&
         type != PJ::PrimitiveType::kUnspecified;
}

/// The samples of a numeric series, without nulls and non-finite values; nullopt for any other column.
std::optional<traj::Series> toSeries(const PJ::sdk::MaterializedSeriesView& view) {
  const auto stamps = view.timestamps();
  if (stamps.size() != view.rowCount()) {
    return std::nullopt;
  }
  traj::Series out;
  out.t.reserve(view.rowCount());
  out.v.reserve(view.rowCount());
  const auto append = [&](const auto* values) {
    if (values == nullptr) {
      return false;
    }
    for (size_t i = 0; i < view.rowCount(); ++i) {
      const auto v = static_cast<double>(values[i]);
      if (!view.isNull(i) && std::isfinite(v)) {
        out.t.push_back(stamps[i]);
        out.v.push_back(v);
      }
    }
    return true;
  };
  bool numeric = false;
  switch (view.type()) {
    case PJ::PrimitiveType::kFloat64:
      numeric = append(view.valuesAsFloat64());
      break;
    case PJ::PrimitiveType::kFloat32:
      numeric = append(view.valuesAsFloat32());
      break;
    case PJ::PrimitiveType::kInt8:
      numeric = append(view.valuesAsInt8());
      break;
    case PJ::PrimitiveType::kInt16:
      numeric = append(view.valuesAsInt16());
      break;
    case PJ::PrimitiveType::kInt32:
      numeric = append(view.valuesAsInt32());
      break;
    case PJ::PrimitiveType::kInt64:
      numeric = append(view.valuesAsInt64());
      break;
    case PJ::PrimitiveType::kUint8:
      numeric = append(view.valuesAsUint8());
      break;
    case PJ::PrimitiveType::kUint16:
      numeric = append(view.valuesAsUint16());
      break;
    case PJ::PrimitiveType::kUint32:
      numeric = append(view.valuesAsUint32());
      break;
    case PJ::PrimitiveType::kUint64:
      numeric = append(view.valuesAsUint64());
      break;
    case PJ::PrimitiveType::kBool:
    case PJ::PrimitiveType::kString:
    case PJ::PrimitiveType::kUnspecified:
      break;
  }
  if (!numeric) {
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

/// A trajectory being written. One on a streaming dataset is extended with every new sample until the dataset goes
/// away; its anchor and timeline are pinned at creation, so later samples line up with earlier ones.
struct LiveTrajectory {
  traj::Selection selection;
  traj::Config config;
  PJ::sdk::ObjectTopicHandle tf_topic{};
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
      dialog_.setOnRefreshCatalog([this]() { return refreshCatalog(); });
      // onDataChanged() is advisory and the host never calls it, so the panel's poll also drives the live trajectories.
      dialog_.setOnPoll([this]() {
        const bool changed = refreshCatalog();
        extendLiveTrajectories();
        return changed;
      });
      dialog_.setOnInputsChanged([this]() { updateSpan(); });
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
    updateSpan();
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
    auto snapshot = toolboxHost().catalogSnapshotV2();
    if (!snapshot) {
      return false;
    }
    traj::Catalog catalog;
    const auto topics = snapshot->topics();
    const auto fields = snapshot->fields();
    for (const auto& source : snapshot->dataSources()) {
      traj::DatasetFields& d = catalog.emplace_back();
      d.name = std::string(PJ::sdk::toStringView(source.name));
      d.id = source.handle.id;
      for (uint32_t t = 0; t < source.topic_count; ++t) {
        const auto& topic = topics[source.first_topic + t];
        const std::string topic_name(PJ::sdk::toStringView(topic.name));
        for (uint32_t f = 0; f < topic.field_count; ++f) {
          const auto& field = fields[topic.first_field + f];
          if (isNumericType(PJ::sdk::fromAbiType(field.type))) {
            d.fields.push_back(
                {PJ::sdk::markerSeriesKey(topic_name, PJ::sdk::toStringView(field.name)), topic_name, field.handle});
          }
        }
      }
    }
    for (const auto& object_topic : snapshot->objectTopics()) {
      const auto record = traj::readRecord(PJ::sdk::toStringView(object_topic.metadata_json));
      const auto it = std::find_if(
          catalog.begin(), catalog.end(), [&](const traj::DatasetFields& d) { return d.id == object_topic.source.id; });
      if (record && it != catalog.end()) {
        it->trajectories.insert(record->name);
        it->worlds.emplace(record->world, record->anchor);  // every trajectory of a world carries the same anchor
      }
    }
    const bool changed = dialog_.setCatalog(std::move(catalog));
    if (changed) {
      updateSpan();
    }
    return changed;
  }

  void fail(const std::string& message) {
    dialog_.setStatus("Error: " + message);
    if (runtimeHostBound()) {
      runtimeHost().reportMessage(PJ::ToolboxMessageLevel::kError, "Trajectory Creator: " + message);
    }
  }

  PJ::Expected<traj::Series> readField(const traj::DatasetFields& dataset, const std::string& path) {
    const traj::NumericField* field = dataset.field(path);
    if (field == nullptr) {
      return PJ::unexpected("series '" + path + "' is not in dataset '" + dataset.name + "'");
    }
    const auto view = toolboxHost().readSeries(field->handle);
    if (!view) {
      return PJ::unexpected("cannot read '" + path + "': " + view.error());
    }
    auto series = toSeries(*view);
    if (!series || series->t.empty()) {
      return PJ::unexpected("series '" + path + "' has no numeric samples");
    }
    return std::move(*series);
  }

  PJ::Expected<traj::Inputs> readInputs(const traj::DatasetFields& dataset, const traj::Selection& selection) {
    traj::Inputs inputs;
    for (size_t i = 0; i < selection.pos.size(); ++i) {
      auto series = readField(dataset, selection.pos[i]);
      if (!series) {
        return PJ::unexpected(series.error());
      }
      inputs.pos[i] = std::move(*series);
    }
    for (size_t i = 0; i < selection.att.size(); ++i) {
      auto series = readField(dataset, selection.att[i]);
      if (!series) {
        return PJ::unexpected(series.error());
      }
      inputs.att[i] = std::move(*series);
    }
    return inputs;
  }

  /// Recomputes the time range the slider spans. Reads the input series, so it runs when they change, not on a timer.
  void updateSpan() {
    dialog_.setSpan(std::nullopt);
    if (!toolboxHostBound()) {
      return;
    }
    const traj::Settings& s = dialog_.settings();
    const auto selection = traj::resolveSelection(s, dialog_.catalog());
    if (!selection) {
      return;
    }
    const auto inputs = readInputs(*traj::datasetWithId(dialog_.catalog(), selection->dataset), *selection);
    if (!inputs) {
      return;
    }
    const auto span = traj::sliderSpan(*inputs, s.attitude_kind);
    if (!span) {
      return;
    }
    // The display axis is the absolute time shifted by the dataset's display offset; one converted sample gives it.
    double offset_s = 0.0;
    const PJ::sdk::DataSourceHandle source{selection->dataset};
    if (const auto playback = services().get<PJ::sdk::PlaybackHostService>()) {
      if (const auto shown = playback->toDisplayTimeForSource(source, span->first)) {
        offset_s = *shown - static_cast<double>(span->first) * 1e-9;
      }
    }
    dialog_.setSpan(span, offset_s);
  }

  /// A topic name must be new: the host returns the existing topic for a repeated name, and a second pass of poses
  /// would interleave with the first on the same TF edge.
  PJ::Status checkTopicIsNew(PJ::DatasetId dataset, const std::string& topic) {
    const auto* reader = objectReadHost();
    const bool in_host = reader != nullptr && reader->lookupTopicOnDataset(dataset, topic).has_value();
    if (in_host || created_.count({dataset, topic}) != 0) {
      return PJ::unexpected("topic '" + topic + "' already exists in this dataset; pick another trajectory name");
    }
    return PJ::okStatus();
  }

  /// Writes the samples after `after_ns` to the TF topic. Returns how many were written.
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
      ++written;
    }
    return written;
  }

  /// Writes the vehicle model once, at the first sample: the entity never expires and follows the vehicle frame, so
  /// one write covers the whole trajectory, a streaming one included.
  PJ::Status publishModel(
      PJ::DatasetId dataset, const std::string& topic, const traj::Settings& s, double size_m,
      const std::string& vehicle_frame, int64_t ts_ns) {
    auto& host = toolboxHost();
    auto handle = host.registerObjectTopicOnDataset(dataset, topic, PJ::sdk::BuiltinObjectType::kSceneEntities);
    if (!handle) {
      return PJ::unexpected("cannot create topic '" + topic + "': " + handle.error());
    }
    created_.insert({dataset, topic});
    PJ::sdk::SceneEntities batch;
    batch.entities.push_back(traj::vehicleEntity(s.vehicle_model, size_m, s.vehicle_axes, vehicle_frame, ts_ns));
    const std::vector<uint8_t> bytes = PJ::serializeSceneEntities(batch);
    if (auto pushed = host.pushOwnedObject(*handle, ts_ns, PJ::Span<const uint8_t>(bytes.data(), bytes.size()));
        !pushed) {
      return PJ::unexpected("cannot write the model: " + pushed.error());
    }
    return PJ::okStatus();
  }

  void create() {
    if (!toolboxHostBound() || !runtimeHostBound()) {
      return fail("host services are not bound");
    }
    refreshCatalog();
    const traj::Settings& s = dialog_.settings();
    const auto request = traj::validateRequest(s, dialog_.catalog());
    if (!request) {
      return fail(request.error());
    }
    const traj::DatasetFields& dataset = *traj::datasetWithId(dialog_.catalog(), request->selection.dataset);
    const bool stream = traj::isStream(dataset.name);
    const auto inputs = readInputs(dataset, request->selection);
    if (!inputs) {
      return fail(inputs.error());
    }
    auto config = traj::configFrom(s);
    if (!config) {
      return fail(config.error());
    }
    const auto model_size = traj::modelSize(s);
    if (!model_size) {
      return fail(model_size.error());
    }
    const bool with_model = s.vehicle_model != traj::VehicleModel::kNone;
    if (const auto span = traj::sliderSpan(*inputs, s.attitude_kind); span && !stream) {
      traj::applyRange(s, *span, *config);
    }
    if (request->existing_anchor) {
      config->anchor = request->existing_anchor->point;
    }
    const traj::Result built = traj::buildTrajectory(*config, *inputs);
    if (!built.error.empty()) {
      return fail(built.error);
    }

    const std::string tf_name = "_trajectory/" + request->name;
    const std::string model_name = tf_name + "/model";
    if (auto fresh = checkTopicIsNew(dataset.id, tf_name); !fresh) {
      return fail(fresh.error());
    }
    if (auto fresh = checkTopicIsNew(dataset.id, model_name); with_model && !fresh) {
      return fail(fresh.error());
    }

    auto& host = toolboxHost();
    // The host feeds a dataset's TF buffer only for datasets reported by notifyDataChanged(), and it reports a
    // dataset only when an ingest context was created or released on it since the last notify. Without this, the
    // topic exists but the 3D scene never reads it. The context is released after the writes, before the notify.
    DatasetIngestScope ingest(runtimeHost(), dataset.id);
    PJ::sdk::ObjectTopicMetadataBuilder metadata;
    traj::writeRecord({request->name, request->world, {s.wgs84(), built.anchor}}, metadata);
    auto tf_topic = host.registerObjectTopicOnDataset(
        dataset.id, tf_name, PJ::sdk::BuiltinObjectType::kFrameTransforms, std::move(metadata));
    if (!tf_topic) {
      return fail("cannot create topic '" + tf_name + "': " + tf_topic.error());
    }
    created_.insert({dataset.id, tf_name});

    LiveTrajectory live;
    live.selection = request->selection;
    live.config = *config;
    live.config.anchor = built.anchor;
    live.config.timeline = built.timeline;
    live.tf_topic = *tf_topic;
    live.world_frame = request->world;
    live.vehicle_frame = request->name;
    live.last_ts_ns = built.samples.back().ts_ns;

    const auto written = publish(live, built.samples, std::nullopt);
    if (!written) {
      return fail(written.error());
    }
    if (with_model) {
      const int64_t first_ns = built.samples.front().ts_ns;
      if (auto drawn = publishModel(dataset.id, model_name, s, *model_size, request->name, first_ns); !drawn) {
        return fail(drawn.error());
      }
    }
    ingest.release();
    runtimeHost().notifyDataChanged();
    if (stream) {
      live_.push_back(std::move(live));
    }

    std::string message =
        "Created " + std::to_string(*written) + " poses '" + request->world + "' -> '" + request->name + "' in " +
        tf_name + (with_model ? " with a model in " + model_name : std::string()) + " of '" + dataset.name + "'";
    if (built.skipped != 0) {
      message += " (" + std::to_string(built.skipped) + " invalid quaternions skipped)";
    }
    message += (request->existing_anchor ? ". Anchor of world '" : ". New world '") + request->world + "', anchor " +
               (s.wgs84() ? "(lat, lon, alt) " : "(NED m) ") + std::to_string(built.anchor.x) + ", " +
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
      const traj::DatasetFields* dataset = traj::datasetWithId(dialog_.catalog(), it->selection.dataset);
      if (dataset == nullptr) {
        it = live_.erase(it);
        continue;
      }
      // Rebuilds from the whole series each time, so the cost grows with the stream's length.
      const auto inputs = readInputs(*dataset, it->selection);
      if (!inputs) {
        ++it;
        continue;
      }
      const traj::Result built = traj::buildTrajectory(it->config, *inputs);
      if (!built.error.empty() || built.samples.empty() || built.samples.back().ts_ns <= it->last_ts_ns) {
        ++it;
        continue;
      }
      DatasetIngestScope ingest(runtimeHost(), dataset->id);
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

  traj::TrajectoryDialog dialog_;
  std::set<std::pair<PJ::DatasetId, std::string>> created_;
  std::vector<LiveTrajectory> live_;
  bool callbacks_wired_ = false;
  bool extending_ = false;
};

}  // namespace

PJ_TOOLBOX_PLUGIN(TrajectoryCreator, kTrajectoryCreatorManifest)
PJ_DIALOG_PLUGIN(pj_drone::trajectory::TrajectoryDialog, kTrajectoryCreatorManifest)
