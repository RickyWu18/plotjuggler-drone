#include "catalog.hpp"

#include <algorithm>
#include <utility>

namespace pj_drone::trajectory {

const NumericField* DatasetFields::field(const std::string& path) const {
  const auto it = std::find_if(fields.begin(), fields.end(), [&](const NumericField& f) { return f.path == path; });
  return it == fields.end() ? nullptr : &*it;
}

const WorldAnchor* DatasetFields::world(const std::string& world_name) const {
  const auto it = worlds.find(world_name);
  return it == worlds.end() ? nullptr : &it->second;
}

const DatasetFields* datasetNamed(const Catalog& catalog, const std::string& name) {
  const auto it = std::find_if(catalog.begin(), catalog.end(), [&](const DatasetFields& d) { return d.name == name; });
  return it == catalog.end() ? nullptr : &*it;
}

const DatasetFields* datasetWithId(const Catalog& catalog, PJ::DatasetId id) {
  const auto it = std::find_if(catalog.begin(), catalog.end(), [&](const DatasetFields& d) { return d.id == id; });
  return it == catalog.end() ? nullptr : &*it;
}

PJ::Expected<Selection> resolveSelection(const Settings& s, const Catalog& catalog) {
  std::vector<const FieldRef*> used;
  for (const FieldRef& f : s.pos_fields) {
    used.push_back(&f);
  }
  for (size_t i = 0; i < s.attitudeCount(); ++i) {
    used.push_back(&s.att_fields[i]);
  }
  if (std::any_of(used.begin(), used.end(), [](const FieldRef* f) { return f->empty(); })) {
    return PJ::unexpected("drop a series on every position and attitude field");
  }
  const std::string& dataset_name = used.front()->dataset;
  if (std::any_of(used.begin(), used.end(), [&](const FieldRef* f) { return f->dataset != dataset_name; })) {
    return PJ::unexpected("position and attitude series must come from the same dataset");
  }
  const DatasetFields* dataset = datasetNamed(catalog, dataset_name);
  if (dataset == nullptr) {
    return PJ::unexpected("dataset '" + dataset_name + "' is not loaded");
  }
  Selection selection;
  selection.dataset = dataset->id;
  for (size_t i = 0; i < kPositionFields; ++i) {
    selection.pos[i] = s.pos_fields[i].path;
  }
  for (size_t i = 0; i < s.attitudeCount(); ++i) {
    selection.att.push_back(s.att_fields[i].path);
  }
  return selection;
}

const WorldAnchor* selectedWorld(const Settings& s, const Catalog& catalog) {
  const DatasetFields* dataset = datasetNamed(catalog, s.pos_fields[0].dataset);
  return dataset == nullptr || s.world_select.empty() ? nullptr : dataset->world(s.world_select);
}

PJ::Expected<Request> validateRequest(const Settings& s, const Catalog& catalog) {
  auto selection = resolveSelection(s, catalog);
  if (!selection) {
    return PJ::unexpected(selection.error());
  }
  const DatasetFields& dataset = *datasetWithId(catalog, selection->dataset);
  const WorldAnchor* existing = selectedWorld(s, catalog);
  const std::string& world = existing != nullptr ? s.world_select : s.world_frame;
  if (s.name.empty() || world.empty()) {
    return PJ::unexpected("the trajectory name and the world name must not be empty");
  }
  // The trajectory name is also its vehicle frame, so it must not be a world frame.
  if (s.name == world || dataset.world(s.name) != nullptr) {
    return PJ::unexpected("'" + s.name + "' is a world in this dataset; pick another trajectory name");
  }
  if (existing == nullptr && dataset.world(world) != nullptr) {
    return PJ::unexpected("world '" + world + "' already exists in this dataset; select it in the World list");
  }
  if (dataset.trajectories.count(world) != 0) {
    return PJ::unexpected("'" + world + "' is a trajectory in this dataset; pick another world name");
  }
  // The two horizontal components are one measurement and share its timestamps.
  const NumericField* x = dataset.field(s.pos_fields[0].path);
  const NumericField* y = dataset.field(s.pos_fields[1].path);
  if (x == nullptr || y == nullptr || x->topic != y->topic) {
    return PJ::unexpected(
        s.wgs84() ? "latitude and longitude must come from the same topic" : "x and y must come from the same topic");
  }
  if (existing != nullptr && existing->wgs84 != s.wgs84()) {
    return PJ::unexpected(
        "world '" + world + "' is anchored in " + (existing->wgs84 ? "WGS84" : "Cartesian") +
        " coordinates; use the same position type or another world name");
  }
  Request request;
  request.selection = std::move(*selection);
  request.name = s.name;
  request.world = world;
  if (existing != nullptr) {
    request.existing_anchor = *existing;
  }
  return request;
}

}  // namespace pj_drone::trajectory
