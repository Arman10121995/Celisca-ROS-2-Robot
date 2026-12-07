# V5: PX4 flight on PyBullet (December 7, 2026)

**Status: implemented, experimental. PX4 v1.16.2 SITL now flies the Iris on
PyBullet as well as MuJoCo. Eleven flights passed (11/11):**

- **`aerial_course` route:** 3/3.
- **Direct lines on `generated_hills`:** 4/4.
- **Low routes over a ridge on `generated_flight_ridges`:** 4/4.

PyBullet is the third flight backend, after Gazebo (X500) and MuJoCo (Iris).

## Implementation

**`robot_lab_adapter/px4_pybullet_plant.py`** is the MuJoCo plant
(`px4_mujoco_plant.py`) with Bullet physics.

- **Shared with MuJoCo.** The Iris mass, inertia, rotor geometry and motor
  model, the IMU, magnetometer, barometer and GPS, the MAVLink HIL lockstep
  on TCP 4560, and `/px4/odometry_truth`. The MuJoCo plant now separates
  the rotor wrench from how it is applied.
- **The vehicle** is the MuJoCo plant's frame and gear boxes, as one Bullet
  body. The rotor wrench is applied in the world frame every 4 ms step.
- **The world** is the map's SDF collision geometry, read with
  `robot_lab_utils.sdf_world`: primitives, static OBJ/STL meshes as concave
  triangle meshes, and heightmaps as their own grid.

**Launch.** `px4_iris` with `simulator:=pybullet` runs PX4's
external-simulator airframe (`10016_none_iris`) with
`px4_sitl_runtime --plant pybullet`. The takeoff check, controller and
planner are the same as on the other backends. The robot profile and the
registry list PyBullet.

**Two fixes from the first round** (`superseded-friction-0.25/`):

- **Friction.** Bullet multiplies two surfaces' friction coefficients, and
  the default is 0.5 each.
  - An Iris that touched down on a 12° slope of `generated_hills` (90°
    line) slid 1.5 m and rolled over.
  - The plant now gives the world and the vehicle friction 1.0, which
    combines to MuJoCo's and Gazebo's 1.
- **Port retry.** One course run failed at "FCU ready". Its plant could not
  bind TCP 4560 just after the previous run. Both plants now retry the bind
  for up to 60 s.

The first round had passed 2/3 course runs, 3/4 hills lines and 4/4 ridge
routes.

## Results

**`aerial_course`.** The November 13 protocol:
`qualify_drone_moving.py --plain --goal -35 -40 2.0`. Each run passes the
takeoff check, takes off, flies a checked 5 m route and lands.

| Run | Goal reached | Final position (FCU) | Landed |
|---|---|---|---|
| 1 | 57.5 s | (−35.008, −39.996, 2.023) | 72.4 s |
| 2 | 56.5 s | (−35.011, −39.995, 2.022) | 71.4 s |
| 3 | 56.4 s | (−35.010, −39.996, 2.023) | 66.9 s |

MuJoCo reached the goal in 56.6 s on November 13.

**Terrain** (`scripts/terrain_flight_probe.py`, the
[V9 terrain-flight protocol](../v9-terrain-flight-2026-12-07/README.md)):

| Round | Passed | Lowest clearance | Hover error | Landing grade | Tilt against grade |
|---|---|---|---|---|---|
| `generated_hills`, four lines | 4/4 | 1.49–1.50 m | 0.009–0.031 m | 5.1–16.0° | at most 1.8° |
| Ridge, four routes at 1.2 m | 4/4 | 0.76–0.82 m | 0.010–0.027 m | 8.7–16.9° | at most 3.3° |

On the 205° ridge line the PyBullet Iris landed upright on a 16.9° slope.
The MuJoCo Iris rolled over at about 18° on that line.

## Limits

- **Coverage.** One world per round and three course runs. Isaac has no
  PX4 plant.
- **Camera.** The PyBullet plant has none, so there is no RGB-D mapping or
  observed-obstacle flight.
- **Not modelled.** Rotor drag and wind.

## Reproduce

```bash
COURSE_RUNS='1 2 3' docs/status/evidence/v5-pybullet-flight-2026-12-07/run_round.sh
```

Reports: `course-*.json`, `hills.json` and `ridges.json`. Logs are on the
SSD under `robot_lab_runtime/v5-pybullet-flight-20261207`, and the PX4 runs
are under `robot_lab_runtime/px4/`. Hashes are in `runtime-sha256.txt`.
