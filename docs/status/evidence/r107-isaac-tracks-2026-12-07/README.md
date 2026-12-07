# R10.7: the tracked vehicle on Isaac, by PhysX surface velocity (December 7, 2026)

**Status: implemented, experimental; not passed.** Fixed-flipper
`lab_tracked` launches on Isaac.

- **Passes:** it drives straight, stops on operator loss and maps
  `nav_obstacle` as on MuJoCo and PyBullet.
- **Does not turn cleanly:**
  - a commanded in-place turn reaches about 86–89 % of its angle while the
    hull wanders 0.2–0.6 m;
  - a straight reverse yaws;
  - the Nav2 goal aborts, 0/2.
- **Does not move on terrain.** On `generated_hills` it does not move at
  all.

PhysX surface velocity gives each track link one uniform belt speed with
isotropic friction. That is not Gazebo's belt, which slips across (mu 0.7)
and barely along (mu 150). The contact-force law that the MuJoCo and
PyBullet plants use (`robot_lab_utils/track_drive.py`) is the next step for
Isaac.

## What was built

- **Launch.** `tracked_simulator.launch.py` and `simulated_robot.launch.py`
  accept `simulator:=isaac` for the fixed-flipper vehicle. Variants with
  articulated flippers are refused on Isaac: there are no flipper servos
  there.
  - `isaac_simulator.launch.py` takes `track_config`, the same JSON block
    as the ported plants.
  - The include names `robot_lab_robots` and the vehicle's URDF.
  - The first launch inherited the parent's `robot_package:=auto` and
    failed to spawn (`smoke-auto-package` in the runtime folder).
- **Spawner** (`isaac_spawner.py`).
  - **Commands and odometry.** `TrackDrive` handles `/tracked/cmd_vel`
    (command watchdog, limits, slew) and the dead-reckoned
    `/robot_lab_controller/odom`, as on MuJoCo. It streams the belt twist
    to the runtime.
  - **Turn loop.** The belts' turn closes on the hull's measured yaw rate,
    a gyro reading, as the skid-steer drive already uses. The loop
    integrates the turn shortfall into a bounded boost.
  - **Diagnostics.** `/tracked/belt_state` publishes the command, the belt
    turn and the measured yaw rate.
- **Runtime** (`isaac_runtime.py`, `_track_belts`).
  - Every track link (belts and the locked flippers, kept as separate
    bodies) gets `PhysxSurfaceVelocityAPI` in local space.
  - For a link at rotation R and origin o in the base frame, the surface
    velocity is R^T (V + W × o).
  - The sign follows the forward drive: 5.14 m straight, 1 mm off the
    line, track odometry over truth 1.001 (`flat-drive.json`).
  - The schema's angular surface velocity had no measured effect: a
    0.4 rad/s turn reached 0.83, 0.85 and 0.88 rad with it on, off and
    negated (`probe-open-loop*.txt`). It is not set.

## Results

The November 21 probes ran unchanged with `isaac`
(`r107-tracks-backends-2026-11-21/*_probe.py`, `run_round.sh`).

| Check | Open loop | Turn loop, final |
|---|---|---|
| Forward 0.2 m/s, 8 s: truth / odometry | 1.454 / 1.473 m | 1.283 / 1.326 m, yaw 0.05 rad |
| Turn 0.4 rad/s in place: truth / odometry yaw | 0.83 / 2.09 rad | 1.60 / 1.86 rad |
| Hull travel during the turn | 0.18 m | 0.22 m (0.26–0.58 m in other runs) |
| Reverse 0.15 m/s: truth / odometry | about 0.78 / 0.83 m, yaw −0.35 rad | 0.27 / 0.73 m, yaw −0.23 rad |
| Operator loss (0.4 s watchdog) | stopped, 0.055 m after the fault | stopped, 0.054 m |
| SLAM on `nav_obstacle` | occupied cells within 0.1 m: 100 % | 100 % |
| Nav2 goal (−3, −4) on `nav_obstacle` | 0/2 | 0/2: aborted after about 6 m |
| `generated_hills`, four lines | 0/4, no motion | 0/4, no motion |

- **Belt traces.** `diag*.jsonl` record the belt state against truth at
  4 Hz.
  - The yaw loop holds about 0.37 rad/s against 0.4 commanded, with a belt
    turn of about 2×.
  - The hull still circles a point about 0.37 m away.
  - Leaving the flippers without surface velocity (`diag-hold-main`) made
    the in-place travel worse (0.68 m) and the reverse longer.
- **Terrain.** The hull rested on the pad and never moved
  (`terrain-asleep.json`). Disabling the articulation's sleep then left
  the hull about 1 m below the surface (`terrain-awake.json`). That change
  was reverted, and the cause is open.

## Limits and next step

- Fixed flippers only; no flipper servos on Isaac.
- **Next step.** Isaac needs the contact-force track law: normal-only track
  contacts, PhysX contact reports, and the tangential force from
  `track_drive.contact_forces` applied at each contact point. The MuJoCo
  and PyBullet plants already use it.

## Reproduce

```bash
docs/status/evidence/r107-isaac-tracks-2026-12-07/run_round.sh
python3 docs/status/evidence/r107-isaac-tracks-2026-12-07/belt_diag.py <output>   # belt state against truth
```

Logs are on the SSD under `robot_lab_runtime/r107-isaac-tracks-20261207`, in
the `open-loop/`, `turn-loop-only/` and `asleep/` rounds. Their hashes are in
`runtime-sha256.txt`.
