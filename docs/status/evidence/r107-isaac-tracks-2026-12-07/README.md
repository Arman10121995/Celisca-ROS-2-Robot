# R10.7: the tracked vehicle on Isaac (December 7, 2026)

**Status: implemented, experimental.** Fixed-flipper `lab_tracked` runs on
Isaac with the same contact-force track law as the MuJoCo and PyBullet
plants (`robot_lab_utils/track_drive.py`).

- **Protocol.** The November 21 checks ran unchanged.
- **Probe.** It drives, turns in place and reverses within 2 % of its
  odometry.
- **Missions.**
  - It stops on operator loss and maps `nav_obstacle`.
  - It reaches the Nav2 goal 2/2, at 0.011 m and 0.025 m.
  - It crosses all four `generated_hills` lines (4/4), with contact
    figures inside the range of the other backends.
- **An earlier version failed.** It drove the belts by PhysX surface
  velocity and is kept under `surface-velocity/`. Its in-place turns
  wandered 0.2–0.6 m and Nav2 aborted 0/2.

## Implementation

- **Launch.** `tracked_simulator.launch.py` and `simulated_robot.launch.py`
  accept `simulator:=isaac` for the fixed-flipper vehicle.
  - The articulated-flipper variants are refused there: there are no
    flipper servos on Isaac.
  - `isaac_simulator.launch.py` takes `track_config`, the same JSON block
    as the ported plants.
  - The include names `robot_lab_robots` and the vehicle URDF. The first
    launch inherited `robot_package:=auto` and failed to spawn.
- **Spawner** (`isaac_spawner.py`).
  - `TrackDrive` handles `/tracked/cmd_vel` (command watchdog, limits,
    slew) and the dead-reckoned `/robot_lab_controller/odom`, as on MuJoCo.
  - It sends the slewed belt twist, the track block and the link masses
    to the runtime.
  - `/tracked/belt_state` publishes the twist against the measured yaw
    rate.
- **Runtime** (`isaac_runtime.py`).
  - **Before `world.reset()`** (`_author_track_contacts`): every collider of
    the track links (belts and the locked flippers, 46 colliders) is bound
    to a frictionless physics material.
    - The material's combine mode is `min`, which outranks the default
      `average`, so the contact carries no friction.
    - Each track link gets a `PhysxContactReportAPI`.
  - **Each step** (`_track_forces`):
    - The PhysX contact report gives the belt contacts with the world: the
      normal pointing into the robot, and the load from the normal impulse.
    - Point velocities come from the hull origin's pose difference and the
      body angular rate.
    - `TrackDrive.forces` gives the tangential force at each contact.
      `apply_force_at_pos` applies it to that link for the next step.
  - **Why the material comes first.** Authored after the simulation had
    started, the material never reached PhysX (`diag-force-friction-on.jsonl`).
    The belts kept their friction, the law's force sat at its friction
    bound (about 250 N for 277 N of weight), and the vehicle moved at about
    half its command.
- **Load check.** The measured belt load matches the weight: 225–311 N
  against 277 N.

## Results

Probe: `track_probe.py isaac` (`probe.txt`).

| Phase | Truth | Odometry |
|---|---|---|
| Forward 0.2 m/s | 1.043 m, 0.020 m off the line | 1.048 m |
| Turn 0.4 rad/s in place | 1.413 rad, hull moved 2.5 mm | 1.409 rad |
| Reverse 0.15 m/s | 0.577 m | 0.582 m |

Missions:

- **Operator loss** (`loss.json`): stopped by the 0.4 s watchdog, 0.057 m
  after the fault.
- **SLAM on `nav_obstacle`** (`slam.json`): all occupied cells within 0.1 m
  (median 0.027 m).
- **Nav2 goal (−3, −4) on `nav_obstacle`** (`nav-1.json`, `nav-2.json`):
  2/2, at 0.025 m / 0.066 rad and 0.011 m / 0.050 rad, over a 6.5 m path.
- **`generated_hills`** (`terrain.json`, the V9 terrain-drive protocol):

  | Heading | Reached | Speed | Pitch against grade (RMS) | Track odometry / truth | Steepest grade |
  |---|---|---|---|---|---|
  | 0° | 8.12 m | 0.286 m/s | 0.98° | 1.008 | 21° |
  | 90° | 8.12 m | 0.276 m/s | 1.50° | 1.026 | 35° |
  | 225° | 8.12 m | 0.286 m/s | 0.65° | 1.002 | 10° |
  | 315° | 8.12 m | 0.288 m/s | 0.50° | 1.002 | 13° |

  Gazebo, MuJoCo and PyBullet gave 0.276–0.288 m/s, 0.3–1.5° and
  0.995–1.024 ([terrain round](../v9-terrain-drive-2026-12-07/README.md)).

## The surface-velocity version (`surface-velocity/`)

The first port gave each track link a PhysX surface velocity, as Isaac's
conveyor does.

- **Turn rate.** The schema's angular surface velocity had no measured
  effect: a 0.4 rad/s turn reached 0.83, 0.85 and 0.88 rad with it on, off
  and negated. One linear belt speed per link, with isotropic friction,
  turned the hull at 0.4 of the command open loop. A loop on the measured
  yaw rate raised that to 0.86–0.89.
- **Path.** The hull wandered 0.2–0.6 m in place, straight reverse yawed,
  and Nav2 aborted 0/2.
- **Terrain.** On `generated_hills` the hull never moved. Disabling
  articulation sleep left it 1 m under the surface; that change was
  reverted.

These runs were committed in 4551897f and are kept with their belt traces.

## Limits

- **Flippers.** Fixed flippers only. Flipper servos, stairs and the step
  climb on Isaac are not implemented.
- **Real-time factor.** Isaac ran at about 0.7× real time headless with
  the contact report. The probes judge by simulated time.

## Reproduce

```bash
docs/status/evidence/r107-isaac-tracks-2026-12-07/run_round.sh
python3 docs/status/evidence/r107-isaac-tracks-2026-12-07/belt_diag.py <output>   # belt twist against truth
```

Logs are on the SSD under `robot_lab_runtime/r107-isaac-tracks-20261207`.
The superseded rounds are in `open-loop/`, `turn-loop-only/`,
`surface-velocity-final/` and `asleep/`. All hashes are in
`runtime-sha256.txt`.
