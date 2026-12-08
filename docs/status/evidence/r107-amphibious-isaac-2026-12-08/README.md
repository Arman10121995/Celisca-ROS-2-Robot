# R10.7: the amphibious rover on Isaac Sim (December 8, 2026)

**Status: implemented, experimental. The shore round trip passes 3/3 on
Isaac.** `lab_amphibious` now runs on Isaac through the normal launch
(`simulated_robot.launch.py simulator:=isaac mode:=marine`).

- **Same pipeline as elsewhere.** It runs the same amphibious controller,
  simulated sensors, estimator and shore navigation as on Gazebo, MuJoCo and
  PyBullet.
- **Same water.** The water forces are the ported Gazebo ones
  (`robot_lab_utils.amphibious_drive`), shared with MuJoCo and PyBullet.
- **Coverage.** The rover now runs on all four backends.

## What changed

**Isaac runtime** (`isaac_runtime.py`):

- **`_amphibious_plant`.** Every physics step:
  - it reads the hull and buoyant-link poses from the USD transform cache,
    and the hull velocity and joint states from the articulation;
  - the shared law computes buoyancy per collision cell, propeller thrust
    and hull drag;
  - those forces are applied with PhysX `apply_force_at_pos`, and the drag
    torque as a force couple.
- **`_author_amphibious_joints`: the law's wheel servos and suspension
  springs as implicit PhysX drives,** with its exact gains and caps:
  - wheels: 12 Nm per rad/s, capped at 8 Nm;
  - suspension: 10,000 N/m and 200 N s/m, capped at 600 N.

  The wheels get the law's target rates every step. Without a fresh wheel
  command the law applies no effort, so the cap then drops to 0. The
  propellers spin freely, as Gazebo's Thruster leaves them.
- **Events.** An `amphibious` event every 0.02 s of simulation carries the
  hull odometry and the plant state.
- **No ground plane** for the rover (the world has its own seabed).

**Isaac spawner and launch.**

- **Spawner.** A new `amphibious_config` parameter. The spawner:
  - forwards `/amphibious/wheels` and `/marine/thrusters/<joint>/force`;
  - publishes `/marine/odometry`, `/marine/imu` and `/amphibious/plant`.
- **Water worlds.** In a water world (one with a Buoyancy system), models
  without collision are no longer static shapes, as on MuJoCo and PyBullet.
- **Launch.** The marine launch's amphibious branch takes Isaac, at 120 Hz
  physics. The robot profile lists Isaac (`apply_launch_edits.py`).

**Marine navigation** (`marine_navigation.py`). A route's time budget (180 s
for surface routes) now counts simulated time. Sensor, operator and control
freshness stay on wall time.

## Results

**Protocol.** The October 30 round trip: spawn on the bank at (−6, 0), goal
1 in the water at (6.3, 0, 0.134), goal 2 back on the bank at
(−5.8, 0, 0.74). Each goal must settle for 1 s.

**Wall timeout.** The workload's limit is wall time. On Isaac it is 900 s,
against 260 s elsewhere, because Isaac ran at 0.42–0.43× real time.

| Run | Water goal | Bank goal | Wall time | Result |
|---|---|---|---|---|
| Isaac 1 | 0.101 m (z 0.139) | 0.099 m (z 0.727) | 316 s | **passed** |
| Isaac 2 | 0.100 m (z 0.139) | 0.100 m (z 0.727) | 320 s | **passed** |
| Isaac 3 | 0.100 m (z 0.139) | 0.101 m (z 0.727) | 321 s | **passed** |
| MuJoCo, regression check | 0.108 m (z 0.139) | 0.075 m (z 0.727) | — | **passed** |

**Reading.**

- Isaac floats and rests at the same heights as the other backends.
  Gazebo's rest on the bank is z 0.728, and its water goal z 0.133–0.134
  ([November 21](../r107-amphibious-backends-2026-11-21/README.md)).
- The three Isaac runs agree to 2 mm.

## Superseded runs

| Folder | Run | What went wrong | Fix |
|---|---|---|---|
| `first-explicit-500hz/` | 1 | The wheel servo and suspension were applied as explicit efforts, which needs 500 Hz physics. Isaac then ran at 0.105× real time, and the controller stopped at once: its envelope check wants `/amphibious/plant` within 0.6 s of wall time. | Implicit drives at 120 Hz (0.43× real time); the plant state is sent every event. |
| `second-water-lid/` | 1 | The rover drove across the water at z 0.33. The visual-only water plane had become a solid static shape. | The water-world rule. |
| `third-wall-budget/` | 1 | Water goal reached, then back up the ramp. The marine route's 180 s wall budget ran out with the rover 0.4 m from the bank goal. | Route budget on simulated time. |

## Limits

- **Speed.** Isaac runs this robot at about 0.43× real time on this host's
  CPU PhysX.
- **No spawner lidar or camera.** As on MuJoCo and PyBullet, the spawner's
  own lidar and camera are off (`scan_rate 0`, `camera_rate 0`). The marine
  pipeline's simulated sensors are the same on every backend.
- **Registry.** It still lists Gazebo only for this robot, as it did after
  the MuJoCo and PyBullet port. The GUI selector therefore does not offer
  the other backends yet.

## Files

- **Scripts.** `apply_launch_edits.py`; `run_round.sh` (the first Isaac
  run and the MuJoCo check); `run_isaac.sh` and `run_isaac2.sh` (the Isaac
  reruns); `run_shore_roundtrip.py`, the November 21 runner with wall
  budgets as arguments. Progress is in `progress*.txt`.
- **Results.** `isaac-*-result.json`, `mujoco-1-result.json` and the
  superseded folders.
- **Runtime.** Logs and traces are in
  `robot_lab_runtime/r107-amphibious-isaac-20261208`; hashes are in
  `runtime-sha256.txt`.
