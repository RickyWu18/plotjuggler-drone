# Trajectory Creator (PJ4)

Toolbox that turns scalar position and attitude series into a trajectory for the PlotJuggler 4 3D scene.

## Features

- **Any position source:** Cartesian x / y / z (NED or ENU; mm, cm, m, ft or a custom factor) or WGS84 latitude /
  longitude / altitude.
- **Units with a custom factor:** each unit selector (length, latitude / longitude, angle) ends with **Custom**. The
  box beside the selector shows the factor of the chosen unit (metres, degrees or radians per unit) and becomes
  editable under Custom. MAVLink `GLOBAL_POSITION_INT` needs degE7 for latitude / longitude and mm for altitude; its
  `ATTITUDE` angles are radians.
- **Optional attitude:** none, heading only, roll / pitch / yaw (3-2-1) or a quaternion (`w,x,y,z`), in
  radians or degrees (degrees by default).
- **Drag and drop:** drag a series from the curve list onto a field, or several series at once to fill the fields in
  order.
- **Time alignment:** position and attitude are interpolated onto one timeline, and the output can be cut to a time
  range.
- **Worlds with shared anchors:** trajectories in the same world share one origin, so they line up in the 3D view. A
  dataset can have several worlds. See [docs/worlds.md](docs/worlds.md).
- **Custom anchor units:** a custom anchor is typed in its own units (length; latitude / longitude for WGS84), set
  apart from the input units. Its axes are the input axes.
- **Standard 3D output:** each trajectory is written back to its source dataset as one topic,
  `_trajectory/<name>` (`FrameTransforms`, `<world>` -> `<name>`).
- **Vehicle model:** optionally a quadcopter or a fixed-wing drawn on the vehicle frame, written to `_trajectory/<name>/model`
  (`SceneEntities`). The size is in metres: the motor-to-motor diagonal (default 5) or the wingspan
  (default 10); the default follows the model until you type a size. The left rotors
  or wing are red, the right ones green; the rotor discs are translucent. The 3D layer's own **Opacity** setting
  (0.6 by default) also applies: set it to 1 for an opaque body.
- **Streaming:** on a streaming dataset, the trajectory grows as new data arrives.

Needs PlotJuggler with SDK 0.38.0 or later.

## Quick start

1. Open **Trajectory Creator** from the toolbox menu.
2. Choose the position coordinates. Drag a series onto each of the X, Y and Z fields (latitude, longitude and altitude
   for WGS84). X and Y must come from the same topic.
3. Optional: choose an attitude mode and drag its series onto the attitude fields.
4. Check the trajectory name. Dropping the X / Y series fills it with their topic name until you type another name.
   Keep the world name `world`, or enter another one.
5. Click **Create trajectory**. The status line shows the number of poses and the world's anchor.
6. In the 3D tab, drag `_trajectory/<name>` onto the view. Right-click the frame's axes to show a trail. With a
   model, dragging `_trajectory/<name>/model` is enough: the 3D view reads every TF topic of the dataset, so the
   model moves with `_trajectory/<name>` without that topic being dropped. Keep the TF topic: it is what moves the
   model.

To compare two flights or two sensors, create both trajectories with the same world name. The second one reuses the
first one's anchor.

## Limits

- A trajectory name can be used once per dataset. To rebuild a trajectory, use a new name.
- Names are checked only against the trajectories and worlds that this toolbox created. They are not checked against
  TF frames from other sources, such as a ROS bag.
- Streaming: the output topics have no retention limit yet, and each update reads the full input series again.
