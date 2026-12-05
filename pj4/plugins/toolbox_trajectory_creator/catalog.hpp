#pragma once

#include <array>
#include <map>
#include <optional>
#include <pj_base/expected.hpp>
#include <pj_base/sdk/plugin_data_api.hpp>
#include <pj_base/types.hpp>
#include <set>
#include <string>
#include <string_view>
#include <vector>

#include "trajectory_settings.hpp"
#include "world_record.hpp"

// The loaded datasets as the panel sees them, and the checks that turn the settings into a trajectory to create.

namespace pj_drone::trajectory {

/// A numeric series. `path` is "topic/field", the name the host gives a dropped series.
struct NumericField {
  std::string path;
  std::string topic;
  PJ::sdk::FieldHandle handle{};

  bool operator==(const NumericField& o) const {
    return path == o.path && topic == o.topic && handle.topic.id == o.handle.topic.id && handle.id == o.handle.id;
  }
};

/// A dataset, its numeric series and the worlds and trajectories already on it.
struct DatasetFields {
  std::string name;
  PJ::DatasetId id = 0;
  std::vector<NumericField> fields;
  std::map<std::string, WorldAnchor> worlds;
  std::set<std::string> trajectories;

  bool operator==(const DatasetFields&) const = default;

  const NumericField* field(const std::string& path) const;
  const WorldAnchor* world(const std::string& world_name) const;
};

using Catalog = std::vector<DatasetFields>;

/// The host names every streaming dataset "[stream] <label>"; the catalog has no stream flag.
inline bool isStream(std::string_view dataset_name) {
  return dataset_name.starts_with("[stream] ");
}

const DatasetFields* datasetNamed(const Catalog& catalog, const std::string& name);
const DatasetFields* datasetWithId(const Catalog& catalog, PJ::DatasetId id);

/// The series a trajectory reads, all from one dataset.
struct Selection {
  PJ::DatasetId dataset = 0;
  std::array<std::string, kPositionFields> pos;
  std::vector<std::string> att;  // one per attitude series of the attitude kind
};

/// The series the settings name. Fails when a field is empty, the series come from several datasets, or their
/// dataset is not loaded.
PJ::Expected<Selection> resolveSelection(const Settings& settings, const Catalog& catalog);

/// The anchor of the world the settings select in the position series' dataset; nullptr for a new world.
const WorldAnchor* selectedWorld(const Settings& settings, const Catalog& catalog);

/// A trajectory to create: its series, its name (also its vehicle frame) and its world.
struct Request {
  Selection selection;
  std::string name;
  std::string world;
  std::optional<WorldAnchor> existing_anchor;  // nullopt: a new world
};

/// The trajectory the settings ask for, checked against the worlds and trajectories already in its dataset.
PJ::Expected<Request> validateRequest(const Settings& settings, const Catalog& catalog);

}  // namespace pj_drone::trajectory
