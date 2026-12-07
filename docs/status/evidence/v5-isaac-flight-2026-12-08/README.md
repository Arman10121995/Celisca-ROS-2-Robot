# V5: PX4 flight on Isaac Sim (December 8, 2026)

**Status: implemented, experimental. PX4 v1.16.2 SITL now flies the Iris on
Isaac Sim physics. Eleven flights passed (11/11):**

- **`aerial_course` route:** 3/3.
- **Direct lines on `generated_hills`:** 4/4.
- **Low routes over a ridge on `generated_flight_ridges`:** 4/4.

This is the same protocol as the PyBullet round
([December 7](../v5-pybullet-flight-2026-12-07/README.md)). PX4 now flies on
all four backends: Gazebo (X500), and MuJoCo, PyBullet and Isaac (Iris).

## Implementation

The physics runs inside Isaac Sim's own Python. Everything else is the
MuJoCo plant's.

**`robot_lab_isaac/px4_isaac_server.py`** (new) runs under Isaac's
`python.sh`, headless.

- **The world.** It builds the map's static geometry with the Isaac
  spawner's own world-shape records (`isaac_runtime._add_world_shapes`;
  heightmaps as meshes), plus a ground plane.
- **The vehicle.** One rigid body with the MuJoCo plant's mass, inertia and
  frame and gear boxes, with friction 1 and the `max` combine, like the
  other plants.
- **Protocol.** It reads its configuration and then one world-frame wrench
  per line on stdin. It applies the wrench for one 4 ms step and replies
  with the pose and velocities through a FIFO (Kit takes over its own
  stdout).

**`robot_lab_adapter/px4_isaac_plant.py`** (new): `IsaacPlant` subclasses
the MuJoCo `Plant`.

- **Shared with the MuJoCo plant.** The rotor and motor model, the IMU,
  magnetometer, barometer and GPS, the MAVLink HIL lockstep on TCP 4560,
  and `/px4/odometry_truth`.
- **Exchange.** Each step it sends the rotor wrench to the server and reads
  back the state.
- **Process group.** The server starts in the plant's process group, so a
  launch stop also ends Kit.

**Launch.**

- `px4_sitl_runtime --plant isaac` starts the plant and waits up to 600 s
  for it to listen before starting PX4, since Kit takes longer to start.
- `simulated_robot.launch.py`, the robot profile and the registry now allow
  `px4_iris` on Isaac (`apply_launch_edits.py`).

## A first round that never flew (`first-guard-skip/`)

`run_round.sh` was to apply the launch edits only if the launch file did not
already allow Isaac. Its check matched an unrelated line, so the edits were
skipped. The first course run stopped at launch ("robot lacks support for
simulator isaac") and the round was stopped. The edits were then applied
directly, and the round script now only builds.

## Results

**`aerial_course`.** `qualify_drone_moving.py --plain --goal -35 -40 2.0`:
takeoff check, takeoff, a checked 5 m route and landing.

| Run | Goal reached | Final position (FCU) | Landed |
|---|---|---|---|
| 1 | 94.5 s | (−34.985, −39.959, 2.006) | 141.5 s |
| 2 | 85.6 s | (−34.972, −39.962, 2.007) | 112.6 s |
| 3 | 84.0 s | (−34.956, −39.958, 2.007) | 100.1 s |

The times count from the launch, including the Isaac server's start-up;
PyBullet reached the goal at 56–58 s.

**Terrain** (`scripts/terrain_flight_probe.py`, the
[V9 terrain-flight protocol](../v9-terrain-flight-2026-12-07/README.md)):

| Round | Passed | Lowest clearance | Hover error | Landing grade | Tilt against grade |
|---|---|---|---|---|---|
| `generated_hills`, four lines | 4/4 | 1.49–1.50 m | 0.011–0.026 m | 5.1–16.0° | at most 1.8° |
| Ridge, four routes at 1.2 m | 4/4 | 0.76–0.81 m | 0.006–0.026 m | 8.6–16.2° | at most 2.8° |

- Every landing was upright.
- On the 205° ridge line the Isaac Iris landed upright on a 16.2° slope,
  where the MuJoCo Iris had rolled over at about 18°.

## Limits

- **Coverage.** One world per round and three course runs.
- **Camera.** The Isaac plant has no camera, so there is no RGB-D mapping or
  observed-obstacle flight.
- **Not modelled.** Rotor drag and wind.

## Reproduce

```bash
COURSE_RUNS='1 2 3' docs/status/evidence/v5-isaac-flight-2026-12-08/run_round.sh
```

- **Reports.** `course-*.json`, `hills.json` and `ridges.json`.
- **Logs.** On the SSD under `robot_lab_runtime/v5-isaac-flight-20261208`;
  the PX4 runs, with the plant and Isaac server logs, are under
  `robot_lab_runtime/px4/`.
- **Hashes.** `runtime-sha256.txt`.
