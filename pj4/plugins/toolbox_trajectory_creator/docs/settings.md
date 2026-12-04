# Settings

Short notes on the dialog. For the World group, read [worlds.md](worlds.md).

## Input: position

- Drag one series onto a field, or up to three series at once onto the group to fill X, Y and Z in order. X and Y (latitude and
  longitude) must come from the same topic. Z can come from another one.
- **Axes:** NED (x north, y east, z down), common in PX4 and ArduPilot, or ENU (x east, y north, z up), common in ROS.
  If the track looks mirrored, the axes are wrong.

<!-- TODO image: NED vs ENU axes, seen from above -->

## Input: attitude

- Optional. With **None** the vehicle is drawn level, nose to the north.
- Angles follow the drone convention: north-east-down reference, forward-right-down body, heading clockwise from north.
  Convert ROS quaternions first.
- Drag several series at once to fill the fields in order: heading 1, roll / pitch / yaw 3, quaternion 4 (w, x, y, z).

## Input: time range

- Drag the two handles of the slider to cut the start and the end. The colored part between them is the time that is
  used. Disabled for live streams.
- The slider spans only the time where every series has data (nothing is extrapolated), so it appears once all the
  series are set. The trajectory uses the timestamps of the faster source.

## Output

- **Vehicle axes:** FRD (drone) or FLU (ROS). Only changes how the vehicle's axes are drawn.
- **Trajectory name:** the name of the trajectory and of its vehicle frame. It cannot be reused in the same dataset.

<!-- TODO image: FRD vs FLU vehicle axes -->

If **Create trajectory** fails, the status line at the bottom says why.
