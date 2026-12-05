#pragma once

#include <optional>
#include <pj_base/sdk/object_topic_metadata.hpp>
#include <string>
#include <string_view>

#include "trajectory_math.hpp"

// The `tf` topic metadata of every trajectory names it, its world and the world's anchor, so a later trajectory finds
// the anchor and the names already taken in the dataset. The anchor is written once, at registration: the host has no
// call to change a topic's metadata later.

namespace pj_drone::trajectory {

/// A world's anchor in the form of Result::anchor.
struct WorldAnchor {
  bool wgs84 = false;
  Vec3 point;

  bool operator==(const WorldAnchor&) const = default;
};

struct TrajectoryRecord {
  std::string name;
  std::string world;
  WorldAnchor anchor;
};

/// Adds the record to a topic's metadata. Every value is a string: hosts keep only string fields.
void writeRecord(const TrajectoryRecord& record, PJ::sdk::ObjectTopicMetadataBuilder& metadata);

/// The record in a topic's metadata JSON; nullopt for any other topic.
std::optional<TrajectoryRecord> readRecord(std::string_view metadata_json);

}  // namespace pj_drone::trajectory
