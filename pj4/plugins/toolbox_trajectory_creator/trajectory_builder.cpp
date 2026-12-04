#include "trajectory_builder.hpp"

#include <algorithm>
#include <array>
#include <limits>
#include <utility>

namespace pj_drone::trajectory {
namespace {

constexpr double kDegToRad = std::numbers::pi / 180.0;

template <typename T>
struct Timed {
  int64_t ts_ns;
  T value;
};

/// Value of the last sample at or before t; nullopt before the first sample.
std::optional<double> holdAt(const Series& s, int64_t t) {
  const auto it = std::upper_bound(s.t.begin(), s.t.end(), t);
  if (it == s.t.begin()) {
    return std::nullopt;
  }
  return s.v[static_cast<size_t>(it - s.t.begin()) - 1];
}

/// Index pair bracketing t and the fraction between them; nullopt outside [front, back] (no extrapolation).
template <typename T>
std::optional<std::pair<size_t, double>> bracket(const std::vector<Timed<T>>& s, int64_t t) {
  if (s.empty() || t < s.front().ts_ns || t > s.back().ts_ns) {
    return std::nullopt;
  }
  const auto it =
      std::lower_bound(s.begin(), s.end(), t, [](const Timed<T>& e, int64_t value) { return e.ts_ns < value; });
  const size_t hi = static_cast<size_t>(it - s.begin());
  if (s[hi].ts_ns == t || hi == 0) {
    return std::make_pair(hi, 0.0);
  }
  const size_t lo = hi - 1;
  const double f = static_cast<double>(t - s[lo].ts_ns) / static_cast<double>(s[hi].ts_ns - s[lo].ts_ns);
  return std::make_pair(lo, f);
}

std::optional<double> linearAt(const Series& s, int64_t t) {
  if (s.t.empty() || t < s.t.front() || t > s.t.back()) {
    return std::nullopt;
  }
  const auto it = std::lower_bound(s.t.begin(), s.t.end(), t);
  const size_t hi = static_cast<size_t>(it - s.t.begin());
  if (s.t[hi] == t || hi == 0) {
    return s.v[hi];
  }
  const size_t lo = hi - 1;
  const double f = static_cast<double>(t - s.t[lo]) / static_cast<double>(s.t[hi] - s.t[lo]);
  return s.v[lo] + f * (s.v[hi] - s.v[lo]);
}

double metresPerUnit(const Config& c) {
  return c.length_unit == LengthUnit::kCustom ? c.length_scale : presetScale(c.length_unit);
}

double radiansPerUnit(const Config& c) {
  return c.angle_unit == AngleUnit::kCustom ? c.angle_scale : presetScale(c.angle_unit);
}

double degreesPerUnit(const Config& c) {
  return c.geo_unit == GeoUnit::kCustom ? c.geo_scale : presetScale(c.geo_unit);
}

bool validScale(double k) {
  return std::isfinite(k) && k != 0.0;
}

bool consistent(const Series& s) {
  return !s.t.empty() && s.t.size() == s.v.size() && std::is_sorted(s.t.begin(), s.t.end());
}

/// A WGS84 input row in the form the rest of the builder uses: degrees, degrees, metres.
Vec3 wgs84Canonical(const Config& config, const Vec3& in) {
  const double deg = degreesPerUnit(config);
  return {in.x * deg, in.y * deg, in.z * metresPerUnit(config)};
}

/// Input layer -> internal layer for one position (before the origin shift). A WGS84 `in` is already canonical.
Vec3 positionToNed(const Config& config, const Vec3& in, const Geodetic& wgs84_origin) {
  if (config.position_kind == PositionKind::kWgs84) {
    return geodeticToNed({in.x, in.y, in.z}, wgs84_origin);
  }
  const Vec3 metres = metresPerUnit(config) * in;
  return config.axes == WorldAxes::kEnu ? swapNedEnu(metres) : metres;
}

/// Raw position rows (input layer) at the timestamps of the first position series where all three are known.
std::vector<Timed<Vec3>> rawPositions(const Inputs& in) {
  std::vector<Timed<Vec3>> out;
  const Series& first = in.pos[0];
  out.reserve(first.t.size());
  for (size_t i = 0; i < first.t.size(); ++i) {
    const int64_t t = first.t[i];
    const auto y = linearAt(in.pos[1], t);
    const auto z = linearAt(in.pos[2], t);
    if (y && z && (out.empty() || out.back().ts_ns != t)) {
      out.push_back({t, {first.v[i], *y, *z}});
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

std::vector<Timed<double>> headingTimeline(const Config& config, const Inputs& in) {
  const double k = radiansPerUnit(config);
  std::vector<Timed<double>> out;
  const Series& s = in.att[0];
  for (size_t i = 0; i < s.t.size(); ++i) {
    double psi = s.v[i] * k;
    if (!out.empty()) {
      if (out.back().ts_ns == s.t[i]) {
        continue;
      }
      const double prev = out.back().value;
      psi = prev + std::remainder(psi - prev, 2.0 * std::numbers::pi);
    }
    out.push_back({s.t[i], psi});
  }
  return out;
}

/// R_NED<-FRD at the timestamps of the first attitude series.
std::vector<Timed<Quat>> quatTimeline(const Config& config, const Inputs& in, size_t& skipped) {
  const size_t count = attitudeSeriesCount(config.attitude_kind);
  const double k = radiansPerUnit(config);
  std::vector<Timed<Quat>> out;
  const Series& s = in.att[0];
  for (size_t i = 0; i < s.t.size(); ++i) {
    const auto c = attitudeRow(in, count, i);
    if (!c || (!out.empty() && out.back().ts_ns == s.t[i])) {
      continue;
    }
    Quat q;
    if (config.attitude_kind == AttitudeKind::kRpy) {
      q = quatFromEuler321((*c)[0] * k, (*c)[1] * k, (*c)[2] * k);
    } else {
      q = config.quat_order == QuatOrder::kWxyz ? Quat{(*c)[1], (*c)[2], (*c)[3], (*c)[0]}
                                                : Quat{(*c)[0], (*c)[1], (*c)[2], (*c)[3]};
    }
    if (!normalize(q)) {
      ++skipped;
      continue;
    }
    out.push_back({s.t[i], q});
  }
  return out;
}

template <typename T>
size_t countInRange(const std::vector<Timed<T>>& s, int64_t lo, int64_t hi) {
  return static_cast<size_t>(
      std::count_if(s.begin(), s.end(), [&](const Timed<T>& e) { return e.ts_ns >= lo && e.ts_ns <= hi; }));
}

template <typename T>
std::vector<int64_t> stampsInRange(const std::vector<Timed<T>>& s, int64_t lo, int64_t hi) {
  std::vector<int64_t> out;
  for (const auto& e : s) {
    if (e.ts_ns >= lo && e.ts_ns <= hi) {
      out.push_back(e.ts_ns);
    }
  }
  return out;
}

}  // namespace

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
  const bool uses_angles = config.attitude_kind == AttitudeKind::kHeading || config.attitude_kind == AttitudeKind::kRpy;
  if (!validScale(metresPerUnit(config)) || (wgs84 && !validScale(degreesPerUnit(config))) ||
      (uses_angles && !validScale(radiansPerUnit(config)))) {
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
  int64_t lo = config.start_ns.value_or(std::numeric_limits<int64_t>::min());
  int64_t hi = config.end_ns.value_or(std::numeric_limits<int64_t>::max());
  const auto narrow = [&](const Series& s) {
    lo = std::max(lo, s.t.front());
    hi = std::min(hi, s.t.back());
  };
  for (const Series& s : in.pos) {
    narrow(s);
  }
  for (size_t k = 0; k < att_count; ++k) {
    narrow(in.att[k]);
  }
  if (lo > hi) {
    result.error = "the input series and the time range do not overlap";
    return result;
  }

  std::vector<Timed<Vec3>> raw = rawPositions(in);
  if (wgs84) {
    for (auto& e : raw) {
      e.value = wgs84Canonical(config, e.value);
    }
  }
  const auto first_in_range =
      std::find_if(raw.begin(), raw.end(), [&](const Timed<Vec3>& e) { return e.ts_ns >= lo && e.ts_ns <= hi; });
  if (first_in_range == raw.end()) {
    result.error = "no position sample in the time range";
    return result;
  }

  // An input-layer point in the anchor's form. Cartesian conversion ignores the geodetic reference.
  const auto toAnchorForm = [&](const Vec3& in) { return wgs84 ? in : positionToNed(config, in, Geodetic{}); };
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
        const int64_t from = config.start_ns.value_or(std::numeric_limits<int64_t>::min());
        result.anchor = toAnchorForm(
            std::find_if(raw.begin(), raw.end(), [&](const Timed<Vec3>& e) { return e.ts_ns >= from; })->value);
        break;
      }
      case OriginMode::kCustom:
        result.anchor = toAnchorForm(config.custom_origin);
        break;
    }
  }
  const Geodetic wgs84_anchor{result.anchor.x, result.anchor.y, result.anchor.z};
  const Vec3 anchor_ned = wgs84 ? Vec3{} : result.anchor;

  std::vector<Timed<Vec3>> positions;
  positions.reserve(raw.size());
  for (const auto& e : raw) {
    positions.push_back({e.ts_ns, positionToNed(config, e.value, wgs84_anchor) - anchor_ned});
  }

  std::vector<Timed<double>> headings;
  std::vector<Timed<Quat>> quats;
  size_t att_in_range = 0;
  if (config.attitude_kind == AttitudeKind::kHeading) {
    headings = headingTimeline(config, in);
    att_in_range = countInRange(headings, lo, hi);
  } else if (att_count != 0) {
    quats = quatTimeline(config, in, result.skipped);
    att_in_range = countInRange(quats, lo, hi);
    if (quats.empty()) {
      result.error = "no usable attitude sample";
      return result;
    }
  }

  result.timeline = config.timeline.value_or(
      att_count != 0 && att_in_range > countInRange(positions, lo, hi) ? Timeline::kAttitude : Timeline::kPosition);
  if (att_count == 0) {
    result.timeline = Timeline::kPosition;
  }
  const std::vector<int64_t> stamps = result.timeline == Timeline::kPosition ? stampsInRange(positions, lo, hi)
                                      : headings.empty()                     ? stampsInRange(quats, lo, hi)
                                                                             : stampsInRange(headings, lo, hi);

  const Quat vehicle_to_frd = config.vehicle_frame == VehicleFrame::kFlu ? kQuatFrdFromFlu : Quat{};
  result.samples.reserve(stamps.size());
  for (const int64_t t : stamps) {
    const auto p = bracket(positions, t);
    if (!p) {
      continue;
    }
    const Vec3& a = positions[p->first].value;
    const Vec3 ned = p->second == 0.0 ? a : a + p->second * (positions[p->first + 1].value - a);

    Quat ned_from_frd;
    if (!headings.empty()) {
      const auto h = bracket(headings, t);
      if (!h) {
        continue;
      }
      const double psi0 = headings[h->first].value;
      const double psi = h->second == 0.0 ? psi0 : psi0 + h->second * (headings[h->first + 1].value - psi0);
      ned_from_frd = quatFromEuler321(0, 0, psi);
    } else if (!quats.empty()) {
      const auto q = bracket(quats, t);
      if (!q) {
        continue;
      }
      ned_from_frd =
          q->second == 0.0 ? quats[q->first].value : slerp(quats[q->first].value, quats[q->first + 1].value, q->second);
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
