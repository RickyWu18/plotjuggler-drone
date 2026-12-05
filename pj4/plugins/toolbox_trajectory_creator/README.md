# Trajectory Creator (PJ4)

Toolbox that turns scalar position and attitude series into a trajectory for the PlotJuggler 4 3D scene.

## Features

- **Position input:** Cartesian x / y / z (NED or ENU) or WGS84 latitude / longitude / altitude, with selectable units
  or a custom conversion factor.
- **Attitude input (optional):** heading, roll / pitch / yaw, or a quaternion, in degrees or radians.
- **Time alignment:** position and attitude are interpolated onto one timeline and can be cut to a time range.
- **Shared worlds:** trajectories in the same world share one anchor, so they line up in the 3D view. See
  [docs/worlds.md](docs/worlds.md).
- **3D output:** each trajectory is written back to its source dataset as `_trajectory/<name>`.
- **Vehicle model (optional):** a quadcopter or fixed-wing body that follows the trajectory, written to
  `_trajectory/<name>/model`.
- **Streaming:** on a streaming dataset, the trajectory grows as new data arrives.

Needs PlotJuggler with SDK 0.38.0 or later.

## Quick start

1. Open **Trajectory Creator** from the toolbox menu.
2. Set up the position source:
   - Drag and drop the series onto the fields. X and Y must come from the same topic.
   - Make sure the **coordinate** and **unit** are correct.
3. Set up the attitude source (optional):
   - Choose the attitude display for the frame or model: **None** (no rotation), **Heading** (yaw only) or **RPY** / **Quaternion** (full
     rotation).
   - Drag and drop the series onto the fields.
   - Make sure the **unit** is correct.
4. Select or create a world (the root frame). See [docs/worlds.md](docs/worlds.md).
   - Trajectories that should appear in the same scene must share a world.
   - A world takes only one kind of position: GPS (WGS84) or local x / y / z. The two cannot share a world.
5. Select the time range (optional):
   - Cut out outliers in the position, such as the jump when a GPS initializes. A jump can stretch the trajectory
     over a huge area and make it hard to read.
   - Disabled for live streams.
6. Set up the output:
   - Choose the body coordinate: FRD (forward-right-down) or FLU (forward-left-up).
   - Choose a vehicle model (optional).
   - Set the trajectory name. It defaults to the topic name of the X / Y position.
7. Click **Create trajectory**.
   - The trajectory is written to the dataset as `_trajectory/<name>`.
8. Drag and drop the created topic onto an empty scene:
   - Drag `_trajectory/<name>` to show the trajectory only.
   - Drag `_trajectory/<name>/model` to show the model.

## Coordinate conventions

- **World:** ENU (x east, y north, z up), in metres.
- **Body:** FRD (forward-right-down) or FLU (forward-left-up), chosen in the output settings. It only changes how
  the body axes are drawn.

![](./docs/images/coordinate.png)

The core works in NED and FRD. The toolbox converts the input to that, then to the output.

```mermaid
flowchart LR
    subgraph IN["Input"]
        P1["Cartesian x / y / z<br/>(NED or ENU)"]
        P2["WGS84<br/>lat / lon / alt"]
        A["Attitude<br/>(heading, RPY or quaternion)"]
    end
    subgraph CORE["Core"]
        CP["Position<br/>NED w.r.t. anchor"]
        CA["Attitude<br/>FRD to NED<br/>heading clockwise from north<br/>RPY in 3-2-1 order"]
    end
    subgraph OUT["3D scene"]
        OP["Position<br/>world ENU"]
        OA["Orientation<br/>body (FRD or FLU) to ENU"]
    end
    P1 --> CP
    P2 --> CP
    A --> CA
    CP --> OP
    CA --> OA
```

Attitude input must follow the core definition. For other definitions, convert manually.
