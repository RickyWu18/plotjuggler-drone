# Changelog

## [Unreleased]

### Added
- First version, following `docs/trajectory_toolbox_design.md`: builds `_trajectory/<name>` (`kFrameTransforms`,
  `<world>` -> `<name>`) on the source dataset from scalar series.
- Input series are dragged from the curve list onto a field, or several at once to fill the fields in order. x and y
  (latitude and longitude) may come from different topics of one dataset; the panel shows a hint, and y and z are
  interpolated onto the timestamps of x. Choices with a few options use segmented selectors.
- The trajectory name (also the TF frame) is filled with the X / Y topic name when the series is dropped, until the
  user types another name.
- Vehicle model: none, quadcopter or fixed-wing, built from scene primitives at a size in metres and written once to
  `_trajectory/<name>/model` (`kSceneEntities`), locked to the vehicle frame and drawn in the chosen vehicle axes. Left
  rotors / wing red, right green; opaque body, translucent rotor discs; default size 5 m (quadcopter) or 10 m (fixed-wing),
  kept when the user typed one.
- Time range: a two-handle slider over the time where every input series has data; the start and end are shown as seconds or as a clock.
- World list: pick a new world (name field) or an existing world of the dataset (shows its coordinate type and
  anchor).
- Worlds: each world in a dataset has one anchor, set by its first trajectory and reused by the others; stored in the
  trajectory topic metadata. Needs a host with SDK 0.38.0 (object topics in the catalog).
- Position: Cartesian (NED or ENU; mm, cm, m or ft) or WGS84 latitude / longitude / altitude.
- Attitude (reference NED, body FRD): none, heading, roll / pitch / yaw (3-2-1) or a quaternion (`w,x,y,z`), in
  degrees (default) or radians.
- Anchor of a new world: none, auto (first position sample at or after the start time, whatever the attitude
  series) or custom; optional time range; output vehicle axes FRD or FLU.
- Streaming datasets (`[stream] ` prefix): the trajectory follows new data; the time range is disabled. The panel's
  one-second poll extends the trajectory, because the host does not call `onDataChanged()`.
- Units: every unit selector ends with Custom, and the box beside it shows the factor (metres, radians or degrees per
  unit; editable under Custom). WGS84 gets a latitude / longitude unit (deg, degE7, rad) and uses the length unit for
  the altitude (for example mm for MAVLink `GLOBAL_POSITION_INT/alt`). A custom anchor has its own units, independent
  of the input units: a length unit (Cartesian, or WGS84 altitude) and a latitude / longitude unit (WGS84); both
  default to m and deg. A Cartesian custom anchor uses the input axes.
