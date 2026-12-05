#include "trajectory_builder.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <utility>

namespace pj_drone::trajectory {
namespace {

/// Values at strictly increasing timestamps.
template <typename T>
struct Track {
  std::vector<int64_t> t;
  std::vector<T> v;

  void push(int64_t ts, const T& value) {
    t.push_back(ts);
    v.push_back(value);
  }
};

/// Value of the last sample at or before t; nullopt before the first sample.
std::optional<double> holdAt(const Series& s, int64_t t) {
  const auto it = std::upper_bound(s.t.begin(), s.t.end(), t);
  if (it == s.t.begin()) {
    return std::nullopt;
  }
  return s.v[static_cast<size_t>(it - s.t.begin()) - 1];
}

/// Index of the sample at or before `at` and the fraction of the way to the next one; nullopt outside
/// [front, back] (no extrapolation).
std::optional<std::pair<size_t, double>> bracket(const std::vector<int64_t>& t, int64_t at) {
  if (t.empty() || at < t.front() || at > t.back()) {
    return std::nullopt;
  }
  const size_t hi = static_cast<size_t>(std::lower_bound(t.begin(), t.end(), at) - t.begin());
  if (t[hi] == at || hi == 0) {
    return std::make_pair(hi, 0.0);
  }
  const size_t lo = hi - 1;
  return std::make_pair(lo, static_cast<double>(at - t[lo]) / static_cast<double>(t[hi] - t[lo]));
}

std::optional<double> linearAt(const Series& s, int64_t at) {
  const auto b = bracket(s.t, at);
  if (!b) {
    return std::nullopt;
  }
  const size_t i = b->first;
  return b->second == 0.0 ? s.v[i] : s.v[i] + b->second * (s.v[i + 1] - s.v[i]);
}

/// Timestamps of `t` (sorted) within [lo, hi].
std::vector<int64_t> stampsIn(const std::vector<int64_t>& t, int64_t lo, int64_t hi) {
  const auto first = std::lower_bound(t.begin(), t.end(), lo);
  return std::vector<int64_t>(first, std::upper_bound(first, t.end(), hi));
}

bool validScale(double k) {
  return std::isfinite(k) && k != 0.0;
}

bool consistent(const Series& s) {
  return !s.t.empty() && s.t.size() == s.v.size() && std::is_sorted(s.t.begin(), s.t.end());
}

/// An input-layer point in the form of Result::anchor: latitude/longitude (deg) and altitude (m) for WGS84, NED metres
/// for Cartesian input.
Vec3 toAnchorForm(const Config& config, const Vec3& in) {
  if (config.position_kind == PositionKind::kWgs84) {
    return {in.x * config.degrees_per_unit, in.y * config.degrees_per_unit, in.z * config.metres_per_unit};
  }
  const Vec3 metres = config.metres_per_unit * in;
  return config.axes == WorldAxes::kEnu ? swapNedEnu(metres) : metres;
}

/// Positions in anchor form at the timestamps of the first position series where all three are known.
Track<Vec3> anchorFormPositions(const Config& config, const Inputs& in) {
  Track<Vec3> out;
  const Series& first = in.pos[0];
  for (size_t i = 0; i < first.t.size(); ++i) {
    const int64_t t = first.t[i];
    if (!out.t.empty() && out.t.back() == t) {
      continue;
    }
    const auto y = linearAt(in.pos[1], t);
    const auto z = linearAt(in.pos[2], t);
    if (y && z) {
      out.push(t, toAnchorForm(config, {first.v[i], *y, *z}));
    }
  }
  return out;
}

/// The other attitude series hold their previous sample: interpolating raw angles could cross a wrap-around.
std::optional<std::array<double, 4>> attitudeRow(const Inputs& in, size_t count, size_t i) {
  std::array<double, 4> c{in.att[0].v[i], 0, 0, 0};
  for (size_t k = 1; k < count; ++k) {
    const auto v = holdAt(in.att[k], in.att[0].t[i]);
    if (!v) {
      return std::nullopt;
    }
    c[k] = *v;
  }
  return c;
}

/// R_NED<-FRD at the timestamps of the first attitude series. A heading is a rotation about down: slerp between two
/// of them turns the shorter way round, as interpolating the unwrapped angle would.
Track<Quat> attitudeTrack(const Config& config, const Inputs& in, size_t& skipped) {
  const size_t count = attitudeSeriesCount(config.attitude_kind);
  const double k = config.radians_per_unit;
  Track<Quat> out;
  const Series& s = in.att[0];
  for (size_t i = 0; i < s.t.size(); ++i) {
    if (!out.t.empty() && out.t.back() == s.t[i]) {
      continue;
    }
    const auto c = attitudeRow(in, count, i);
    if (!c) {
      continue;
    }
    Quat q;
    switch (config.attitude_kind) {
      case AttitudeKind::kHeading:
        q = quatFromEuler321(0, 0, (*c)[0] * k);
        break;
      case AttitudeKind::kRpy:
        q = quatFromEuler321((*c)[0] * k, (*c)[1] * k, (*c)[2] * k);
        break;
      case AttitudeKind::kQuaternion:
        q = {(*c)[1], (*c)[2], (*c)[3], (*c)[0]};
        break;
      case AttitudeKind::kNone:
        return out;
    }
    if (!normalize(q)) {
      ++skipped;
      continue;
    }
    out.push(s.t[i], q);
  }
  return out;
}

}  // namespace

size_t attitudeSeriesCount(AttitudeKind kind) {
  switch (kind) {
    case AttitudeKind::kNone:
      return 0;
    case AttitudeKind::kHeading:
      return 1;
    case AttitudeKind::kRpy:
      return 3;
    case AttitudeKind::kQuaternion:
      return 4;
  }
  return 0;
}

bool usesAngles(AttitudeKind kind) {
  return kind == AttitudeKind::kHeading || kind == AttitudeKind::kRpy;
}

std::optional<std::pair<int64_t, int64_t>> commonSpan(const Inputs& inputs, AttitudeKind kind) {
  int64_t lo = std::numeric_limits<int64_t>::min();
  int64_t hi = std::numeric_limits<int64_t>::max();
  const auto narrow = [&](const Series& s) {
    lo = std::max(lo, s.t.front());
    hi = std::min(hi, s.t.back());
  };
  for (const Series& s : inputs.pos) {
    narrow(s);
  }
  for (size_t k = 0; k < attitudeSeriesCount(kind); ++k) {
    narrow(inputs.att[k]);
  }
  if (lo > hi) {
    return std::nullopt;
  }
  return std::make_pair(lo, hi);
}

Result buildTrajectory(const Config& config, const Inputs& in) {
  Result result;
  const bool wgs84 = config.position_kind == PositionKind::kWgs84;
  const size_t att_count = attitudeSeriesCount(config.attitude_kind);

  for (const Series& s : in.pos) {
    if (!consistent(s)) {
      result.error = "every position series needs samples with sorted timestamps";
      return result;
    }
  }
  for (size_t k = 0; k < att_count; ++k) {
    if (!consistent(in.att[k])) {
      result.error = "every attitude series needs samples with sorted timestamps";
      return result;
    }
  }
  if (!validScale(config.metres_per_unit) || (wgs84 && !validScale(config.degrees_per_unit)) ||
      (usesAngles(config.attitude_kind) && !validScale(config.radians_per_unit))) {
    result.error = "a unit factor must be a finite number other than zero";
    return result;
  }
  if (wgs84 && !config.anchor && config.origin_mode == OriginMode::kNone) {
    result.error = "WGS84 positions need an origin (Auto or custom)";
    return result;
  }
  if (config.start_ns && config.end_ns && *config.start_ns >= *config.end_ns) {
    result.error = "the start time must be before the end time";
    return result;
  }

  // Valid range: the intersection of every input series and the user's [start, end].
  auto range = commonSpan(in, config.attitude_kind);
  if (range) {
    range->first = std::max(range->first, config.start_ns.value_or(range->first));
    range->second = std::min(range->second, config.end_ns.value_or(range->second));
  }
  if (!range || range->first > range->second) {
    result.error = "the input series and the time range do not overlap";
    return result;
  }
  const int64_t lo = range->first;
  const int64_t hi = range->second;

  const Track<Vec3> raw = anchorFormPositions(config, in);
  const auto first_in_range = std::lower_bound(raw.t.begin(), raw.t.end(), lo);
  if (first_in_range == raw.t.end() || *first_in_range > hi) {
    result.error = "no position sample in the time range";
    return result;
  }

  if (config.anchor) {
    result.anchor = *config.anchor;
  } else {
    switch (config.origin_mode) {
      case OriginMode::kNone:
        result.anchor = {};
        break;
      case OriginMode::kAuto: {
        // Only the position series and the start time pick it, so trajectories that share them share the anchor
        // whatever attitude they use.
        const auto from =
            std::lower_bound(raw.t.begin(), raw.t.end(), config.start_ns.value_or(std::numeric_limits<int64_t>::min()));
        result.anchor = raw.v[static_cast<size_t>(from - raw.t.begin())];
        break;
      }
      case OriginMode::kCustom:
        // A WGS84 custom origin is typed in degrees and metres, whatever the input units.
        result.anchor = wgs84 ? config.custom_origin : toAnchorForm(config, config.custom_origin);
        break;
    }
  }

  const Geodetic wgs84_anchor{result.anchor.x, result.anchor.y, result.anchor.z};
  Track<Vec3> positions;
  positions.t = raw.t;
  positions.v.reserve(raw.v.size());
  for (const Vec3& p : raw.v) {
    positions.v.push_back(wgs84 ? geodeticToNed({p.x, p.y, p.z}, wgs84_anchor) : p - result.anchor);
  }

  Track<Quat> attitude;
  if (att_count != 0) {
    attitude = attitudeTrack(config, in, result.skipped);
    if (attitude.t.empty()) {
      result.error = "no usable attitude sample";
      return result;
    }
  }

  const std::vector<int64_t> position_stamps = stampsIn(positions.t, lo, hi);
  const std::vector<int64_t> attitude_stamps = stampsIn(attitude.t, lo, hi);
  result.timeline =
      att_count == 0 ? Timeline::kPosition
                     : config.timeline.value_or(
                           attitude_stamps.size() > position_stamps.size() ? Timeline::kAttitude : Timeline::kPosition);
  const std::vector<int64_t>& stamps = result.timeline == Timeline::kPosition ? position_stamps : attitude_stamps;

  const Quat vehicle_to_frd = config.vehicle_frame == VehicleFrame::kFlu ? kQuatFrdFromFlu : Quat{};
  result.samples.reserve(stamps.size());
  for (const int64_t t : stamps) {
    const auto p = bracket(positions.t, t);
    if (!p) {
      continue;
    }
    const Vec3& a = positions.v[p->first];
    const Vec3 ned = p->second == 0.0 ? a : a + p->second * (positions.v[p->first + 1] - a);

    Quat ned_from_frd;
    if (att_count != 0) {
      const auto q = bracket(attitude.t, t);
      if (!q) {
        continue;
      }
      const Quat& qa = attitude.v[q->first];
      ned_from_frd = q->second == 0.0 ? qa : slerp(qa, attitude.v[q->first + 1], q->second);
    }

    Quat orientation = kQuatEnuFromNed * ned_from_frd * vehicle_to_frd;
    normalize(orientation);
    result.samples.push_back({t, swapNedEnu(ned), orientation});
  }

  if (result.samples.empty()) {
    result.error = "no sample has both a position and an attitude in the time range";
  }
  return result;
}

}  // namespace pj_drone::trajectory
