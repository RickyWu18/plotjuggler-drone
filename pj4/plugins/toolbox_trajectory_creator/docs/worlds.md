# Worlds

Most of the dialog explains itself: drop the position, drop the attitude, pick a time range, name the output. The
**World** group is the one part worth understanding before you create several trajectories.

## What a world is

In PlotJuggler, the frames of a dataset form a TF tree, and that tree can have **several roots**. This toolbox uses
each root as a **world**: one reference origin that trajectories are drawn from.

- A world is identified by its name. Worlds with different names are **independent** of each other.
- Each world has **one origin**, called its anchor.
- Each world draws only its own (child) trajectories.
- Every trajectory in a world is **drawn from its anchor**.

## Why a world needs an anchor

With only one trajectory, the origin hardly matters. Once you put two trajectories in one world, you want to compare
where they were at the same moment, and that only works if both are measured from the same origin. If each one used
its own origin, the comparison would be wrong. That is why each world defines one origin, its anchor.

For example:

```mermaid
flowchart TB
    subgraph D["One dataset (one TF tree)"]
        W1["world<br/>anchor: GPS point"] --> T1["gps position"]
        W2["local<br/>anchor: x / y / z point"] --> T2["local position"]
        W2 --> T3["local position setpoint"]
    end
```

`local position` and `local position setpoint` share the world `local`. Without a shared anchor, each would start
from its own first sample: both tracks would begin at the same spot on screen, and an offset between where the
vehicle was told to go and where it went would disappear from the view. With the anchor of `local`, both are drawn
from the same origin, so the gap between them is the real tracking error.

## The first trajectory sets the anchor

- The first trajectory created in a world sets its anchor.
  - **None:** no shift. The anchor is the zero of your input coordinates. Cartesian input only.
  - **Auto:** the trajectory starts at the origin of the scene. The anchor is its first position sample (at or after
    the start time, if one is set).
  - **Custom:** any point you choose, typed in the same coordinates and unit as your position series.
- Every later trajectory in that world uses the same anchor. The dialog shows it, and it cannot be changed.
- To get a different anchor, use a different world name.

## Cartesian or GPS, never both

An anchor is either a **Cartesian point** (x / y / z) or a **GPS point** (latitude / longitude / altitude), depending
on the trajectory that created it.

A world takes only trajectories of the same kind. There is no way to know where the zero of a local x / y / z
position lies on the globe, so a GPS track and a local track cannot be placed from the same anchor. The toolbox
refuses to mix them. Put the other kind in its own world instead, like `local` in the diagram above.

Within one kind, inputs can differ. A Cartesian world accepts NED and ENU trajectories in any length unit.

## Good to know

- **Altitude is up to you.** Heights are measured from the anchor's altitude. If one world mixes altitude sources, for
  example GPS altitude and barometric altitude, the tracks are offset in height. That offset is in the data, not a
  bug.
- **Names.** A trajectory name is also a frame name, so it cannot be the same as a world name.
- **The anchor travels with the data.** It is saved on the trajectory's `tf` topic, not in the layout. Trajectories
  made by older versions of this toolbox carry no anchor and do not count as part of a world.
