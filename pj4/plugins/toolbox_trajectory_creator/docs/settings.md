# Settings

Short notes on the dialog. For the World group, read [worlds.md](worlds.md).

## Input: position

- Drag one series onto each field. X and Y (latitude and longitude) must come from the same topic. Z can come from
  another one.
- **Axes:** NED (x north, y east, z down), common in PX4 and ArduPilot, or ENU (x east, y north, z up), common in ROS.
  If the track looks mirrored, the axes are wrong.

<!-- TODO image: NED vs ENU axes, seen from above -->

## Input: attitude

- Optional. With **None** the vehicle is drawn level, nose to the north.
- Angles follow the drone convention: north-east-down reference, forward-right-down body, heading clockwise from north.
  Convert ROS quaternions first.

## Input: time range

- Seconds on the PlotJuggler time axis. Empty means no limit. Disabled for live streams.
- The trajectory covers only the time where every series has data, and uses the timestamps of the faster source.

## Output

- **Vehicle axes:** FRD (drone) or FLU (ROS). Only changes how the vehicle's axes are drawn.
- **Trajectory name:** the name of the trajectory and of its vehicle frame. It cannot be reused in the same dataset.

<!-- TODO image: FRD vs FLU vehicle axes -->

If **Create trajectory** fails, the status line at the bottom says why.
