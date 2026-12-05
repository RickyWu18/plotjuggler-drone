# Worlds

The **World** group is the one part worth understanding before you create several trajectories.

## What a world is

In PlotJuggler, the frames of a dataset form a TF tree, and that tree can have **several roots**. This toolbox uses
each root as a **world**: one reference origin that trajectories are drawn from.

- A world is identified by its name. Worlds with different names are **independent** of each other.
- Each world has **one origin**, called its anchor.
- Each world contains only its own trajectories.
- Every trajectory in a world is **drawn from its anchor**.
- The world frame is **ENU** (x east, y north, z up) in metres, whatever the input axes and units. Its origin is the
  anchor.

```text
dataset (one TF tree)
├── world                   <- root, anchor: GPS point
│   └── gps position
└── local                   <- root, anchor: x / y / z point
    ├── local position
    └── local position setpoint
```

## Why a world needs an anchor

A world needs an anchor for two reasons:

1. It moves the trajectories close to the scene origin.
2. All trajectories drawn in one scene share the same base.

With one trajectory, the origin hardly matters. When you compare two trajectories in one world, the origin decides
what the comparison means. The anchor fixes it.

For example, `local position` and `local position setpoint` share the world `local`. Without a shared anchor, each
would start from its own first sample: both tracks would begin at the same spot on screen, and an offset between
where the vehicle was told to go and where it went would disappear from the view. With the anchor of `local`, both
are drawn from the same origin, so the gap between them is the real tracking error.

## The first trajectory sets the anchor

- The first trajectory created in a world sets its anchor.
  - **None:** no shift. The anchor is the zero of your input coordinates. Cartesian input only.
  - **Auto:** the trajectory starts at the origin of the scene. The anchor is its first position sample (at or after
    the start time, if one is set).
  - **Custom:** any point you choose, typed in the same coordinates as your position series.
- Every later trajectory in that world uses the same anchor, so it must be the same kind of position: GPS
  (latitude / longitude / altitude) or local x / y / z. The two cannot share a world. NED / ENU and any length unit
  can mix. The dialog shows the anchor, and it cannot be changed.
- To get a different anchor, use a different world name.

## Good to know

- **Altitude is up to you.** Heights are measured from the anchor's altitude. If one world mixes altitude sources, for
  example GPS altitude and barometric altitude, the tracks are offset in height. That offset is in the data, not a
  bug.
- **Names.** A trajectory name is also a frame name, so it cannot be the same as a world name.
- **The anchor travels with the data.** It is saved on the trajectory's topic, not in the layout. Trajectories
  made by older versions of this toolbox carry no anchor and do not count as part of a world.
