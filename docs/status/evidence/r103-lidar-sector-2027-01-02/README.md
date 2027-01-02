# Bumperbot's lidar without its RGB-D camera, 2027-01-02

On Gazebo, a Bumperbot started with `rgbd:=false` in a fleet session reports "closer than the minimum range" for 90° of
its lidar. Nav2 then sees nothing ahead. It was recorded twice
([November 14](../swarm-distributed-2026-11-14/README.md), [December 7](../v7-lift-turns-2026-12-07/README.md)). Until
now the advice is to keep the camera on. The cause is not known.

## What is known

- The sector is 90° wide and points to the robot's front. Gazebo renders the lidar with a cube of cameras of 90° each,
  so one whole camera picture is missing or shows something very near.
- The lidar is mounted backwards on this robot, so the front is the back face of that cube.
- Raising the lidar by 8 cm and 15 cm changed nothing (November 14).
- Without the camera, only the `rgbd_camera` sensor is removed from the model. Meshes and frames stay.

## The probe

[sector_probe.py](sector_probe.py) starts a Gazebo server with one Bumperbot, a floor and four walls 3 m away. Every ray
should return a range. It reads four scans each while the robot stands, turns, drives and has stopped again. Each variant
changes one thing:

| Variant | Change |
|---|---|
| `camera` | None: the lidar and the RGB-D camera |
| `no-camera`, `no-camera-again` | The RGB-D camera removed, as in a fleet session; run twice |
| `no-camera-not-visualized` | Also without Gazebo's drawing of the rays |
| `no-camera-no-lidar-mesh` | Also without the lidar's own mesh |
| `no-camera-no-oakd-mesh` | Also without the camera's mesh |
| `no-camera-no-shadows` | Also without shadows |
| `no-camera-10hz` | The lidar at 10 Hz instead of 5 Hz |
| `no-camera-half-turn-range` | Rays from −180° to 180° instead of 0° to 360° |
| `small-camera` | The RGB-D camera kept with 16 × 16 pixels at 1 Hz |
| `no-camera-ogre1` | The older render engine |

Rules, fixed before the run:

1. The fault counts as reproduced if both `no-camera` runs lose rays and `camera` loses none. Otherwise one robot alone
   does not show it, and the next probe needs the fleet session's second robot and its launch.
2. A variant that loses no ray in any of its 16 scans is a candidate fix. It is run three more times before it is used.
3. The smallest change that holds is built into `fleet_session.py`. A change to the robot's own model is not made, because
   its recorded missions belong to that model.

## Results

Pending.
