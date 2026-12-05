# Changelog

## [Unreleased]

## [0.1.0] - 2026-12-05

### Added
- First version: builds a `_trajectory/<name>` TF frame (`<world>` -> `<name>`)
  on the source dataset from scalar series.
- Inputs: drag series from the curve list onto a field, or several at once to fill fields in order. x and y may come
  from different topics; y and z are interpolated onto the timestamps of x. The trajectory name defaults to the X / Y
  topic name until the user types another.
- Position: Cartesian (NED or ENU) or WGS84 latitude / longitude / altitude.
- Attitude: none, heading, roll / pitch / yaw, or quaternion (`w,x,y,z`), in degrees or radians.
- Units: every unit selector ends with Custom (editable factor). WGS84 has separate latitude / longitude and altitude
  units.
- Worlds: pick a new world or an existing one in the dataset. Each world has one anchor, set by its first trajectory and
  reused by the others (none, auto or custom). Needs SDK 0.38.0.
- Vehicle model: none, quadcopter or fixed-wing, drawn from scene primitives at a chosen size and written to
  `_trajectory/<name>/model`. Output vehicle axes FRD or FLU.
- Time range: a two-handle slider over the time where all inputs have data.
- Streaming datasets (`[stream] ` prefix): the trajectory follows new data; the time range is disabled.
