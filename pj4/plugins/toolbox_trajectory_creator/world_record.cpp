#include "world_record.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <nlohmann/json.hpp>
#include <pj_base/number_parse.hpp>

namespace pj_drone::trajectory {
namespace {

// Persisted names: changing one hides the worlds of trajectories created before.
constexpr std::string_view kNameKey = "pj_drone_trajectory_name";
constexpr std::string_view kWorldKey = "pj_drone_trajectory_world";
constexpr std::string_view kAnchorKindKey = "pj_drone_trajectory_anchor_kind";
constexpr std::string_view kAnchorKey = "pj_drone_trajectory_anchor";  // "a,b,c"
constexpr std::string_view kWgs84 = "wgs84";
constexpr std::string_view kNed = "ned";

/// Shortest text that reads back to the same double, with a '.' whatever the C locale.
std::string formatNumber(double value) {
  return nlohmann::json(value).dump();
}

std::string formatAnchor(const Vec3& p) {
  return formatNumber(p.x) + "," + formatNumber(p.y) + "," + formatNumber(p.z);
}

std::optional<Vec3> parseAnchor(std::string_view text) {
  std::array<double, 3> v{};
  for (size_t i = 0; i < v.size(); ++i) {
    const size_t end = i + 1 < v.size() ? text.find(',') : text.size();
    if (end == std::string_view::npos) {
      return std::nullopt;
    }
    const auto value = PJ::parseNumber<double>(text.substr(0, end));
    if (!value || !std::isfinite(*value)) {
      return std::nullopt;
    }
    v[i] = *value;
    text.remove_prefix(std::min(end + 1, text.size()));
  }
  return Vec3{v[0], v[1], v[2]};
}

}  // namespace

void writeRecord(const TrajectoryRecord& record, PJ::sdk::ObjectTopicMetadataBuilder& metadata) {
  metadata.string(kNameKey, record.name)
      .string(kWorldKey, record.world)
      .string(kAnchorKindKey, record.anchor.wgs84 ? kWgs84 : kNed)
      .string(kAnchorKey, formatAnchor(record.anchor.point));
}

std::optional<TrajectoryRecord> readRecord(std::string_view metadata_json) {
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
  if (!name || !world || !kind || !anchor || (*kind != kWgs84 && *kind != kNed)) {
    return std::nullopt;
  }
  const auto point = parseAnchor(*anchor);
  if (!point) {
    return std::nullopt;
  }
  return TrajectoryRecord{*name, *world, {*kind == kWgs84, *point}};
}

}  // namespace pj_drone::trajectory
