# R5.9: Stretch 3 gripper presets and a side-reach pick and place (December 19, 2026)

**Status: implemented, experimental.** Model `asset_hello_stretch3` at
contract identity `ad66dc67…` (URDF `c13d64d0…` in the receipts). The pick
and place passed **3/3 on PyBullet and 3/3 on Isaac** in Display mode on
the new `stretch_side_reach` map. This follows the
[Stretch 3 URDF port](../r59-stretch-urdf-2026-12-19/README.md) (drive, arm
GUI check, one Nav2 seed).

## The task

The Stretch's arm is a lift and a telescope that reach along the base's -y
axis; the wrist adds only about 2 cm across that plane
([IK probe](analysis/ik_line.py)). Its own base supplies the missing axis,
which the mobile fetch does not do yet. So the task is a fixed-base pick:
the robot stands at the origin and both tables lie in the arm's plane.

- `stretch_side_reach`: pickup and place tables, 0.3 x 0.14 m with tops at
  0.60 m, centred at y -0.40 and -0.58 (the tool reaches y -0.64); a loose
  40 mm, 50 g cube on the pickup table. PyBullet and Isaac.
- The pick is planned top-down by `robot_lab_mujoco.arm_pick_place` from the
  stow posture: lift, telescope, wrist yaw, pitch and roll
  (`installed_overlays.yaml`, `asset_hello_stretch3.pick_place`).
- Run with `run_case.sh <simulator> <label>` (the request checker plus a
  20 Hz articulation monitor); `queue.sh` runs several.

## Results (final model)

| Run | Time | Close (finger, rad) | Cube shift at close | Rise / drift | Placed from the target centre |
|---|---|---|---|---|---|
| PyBullet 1 | 35.2 s | 0.114 | 1.1 mm | 100.0 / 1.0 mm | 3.6 mm |
| PyBullet 2 | 34.7 s | 0.114 | 1.0 mm | 100.0 / 1.0 mm | 3.2 mm |
| PyBullet 3 | 34.7 s | 0.114 | 1.0 mm | 100.0 / 1.0 mm | 3.7 mm |
| Isaac 1 | 42.3 s | 0.118 | 0.3 mm | 100.0 / 1.2 mm | 17.3 mm |
| Isaac 2 | 42.1 s | 0.118 | 0.8 mm | 100.1 / 0.3 mm | 18.8 mm |
| Isaac 3 | 42.4 s | 0.118 | 0.6 mm | 100.2 / 1.0 mm | 17.3 mm |

Every run placed the cube on the place table, level and still, judged by
simulator truth ([results](results/)). The Isaac placement offset is along
x: Isaac's measured tool sits about 10 mm from the kinematic estimate there
(`tcp_truth` in the receipts).

## On the same model: drive and the normal GUI ([checks](results/checks/))

The model changed since the [port receipt](../r59-stretch-urdf-2026-12-19/README.md)
(pads, presets, spawn, limits), so its checks were repeated:

| Check | PyBullet | Isaac |
|---|---|---|
| Drive (`sim_drive_check.sh`, nav_empty): straight / spin in place | 0.199 m/s / 0.498 rad/s | 0.196 m/s / 0.481 rad/s |
| Arm GUI (`qualify_urdf_arm_gui.py`): lift Apply, telescope jog, Home, Stop | passed (Stop held 0.305 m, drift 0) | passed (0.271 m, 0.4 mm) |
| Gripper buttons (`--gripper-presets`): Open 0.4, Close 0.02 rad | both fingers on target, skew 0.0003 mrad | skew at most 0.15 mrad |
| Calibrated opening 66 mm | 66.0 mm | 66.0 mm |
| Pick and place from the GUI's pick controls (`--pick-place pickup_cube place_table`, stretch_side_reach) | placed, 35.7 s | placed, 50.5 s |

## Nav2 on the same model ([nav/](results/nav/), `nav.sh`)

`sim_nav_mission.sh` on nav_obstacle with `allow_experimental_assets:=true`,
`--base base_link --robot-radius 0.34`: a detour goal A, cancel and stop,
resume, a near-obstacle goal B; pass within 0.30 m by truth.

| Seed | PyBullet A / B (truth) | Isaac A / B | Stopped after cancel |
|---|---|---|---|
| 1 | 0.088 / 0.123 m | 0.114 / 0.132 m | 0.48 / 0.33 s |
| 2 | 0.094 / 0.263 m | 0.058 / 0.245 m | 0.44 / 0.28 s |
| 3 | 0.022 / 0.197 m | 0.169 / 0.201 m | 0.42 / 0.33 s |

**6/6 passed.** PyBullet seed 1 failed goal B (0.35 m) on the port model;
nothing changed for navigation since, so this is run-to-run spread, and
goal B keeps a thin margin (worst 0.263 m; the AMCL estimate was 0.04-0.07 m
off truth there).

## What it took

Each row was a failed run, kept in [superseded/](superseded/).

| Failure | Cause | Change |
|---|---|---|
| The planner found the start in collision | Welded to the world for planning, the base loses MuJoCo's parent-child filter: the lift carriage overlaps the mast | `exclude_rest_contacts` (opt-in): exclude robot pairs that overlap at the zero pose, as the spawner does |
| Every wrist pitch from -1.17 to -0.57 rad collided | The convex hulls of the last telescope segment and the wrist pitch link overlap 1.5-5.5 mm at every yaw | `exclude_contacts: [[link_arm_l0, link_wrist_pitch]]`, declared |
| The place table at y -0.72 had no IK | The telescope reaches y -0.641 | Tables moved in (y -0.40 and -0.58) |
| The articulation faulted at start: fingers at -0.55 and +0.56 rad | Every joint spawns at 0, which points the gripper straight out into the pickup table | `spawn_at_home` (contract, opt-in): every position joint spawns at its Home (the stow posture) |
| The fingers sagged to -0.34 rad during the swing and knocked the cube | The swing rocked the base up to 0.053 rad/s, past the 0.05 rad/s base-motion hold; each hold reset the finger reference | `base_motion_limits: [0.025, 0.1]` (a fifth of the 0.5 rad/s drive cap) |
| They still sagged; the finger struck the table | The plan paced every joint at 0.3 rad/s; the 0.1 m/s lift lagged its plan by 0.3 m and the arm swept low | `synchronised(..., caps)`: no joint is paced faster than 90 % of its contract cap. Unchanged for every other pick robot (their arm caps are 0.35 or 1.0) |
| A route passed 1.7 mm from the table | Collision-free in the model, not with tracking error | `route_clearance_m: 0.03` (opt-in) on free joint routes, not on straight descents |
| The cube pivoted 45 deg in the pinch | The source fingertips are rounded cups: point contacts | Menagerie rubber pads: 40 x 40 x 20 mm boxes, friction 2 |
| The jaws chattered and slid the cube 2 cm (PyBullet) | Two independent finger servos | The left finger is a mechanical follower (PyBullet gear) |
| As a passive follower on Isaac, it yielded 0.25 rad | A PhysX mimic on a 6e-5 kg m² finger is soft | The follower keeps its servo; `isaac_mechanical_mimic` adds the mimic beside it |
| Isaac pinned the cube 18 mm off-centre; one carry dropped it | Both servos saturate at 2 Nm when closing to 0: they push equally anywhere | `grip_aperture_close`: close to the cube's width less 4 mm on the measured jaw curve; finger kp 80 → 150 so that squeeze is 1.8 Nm, inside the cap |
| The pads slid off on Isaac | The rigid pads met the cube 18 deg off its faces: edge contact (Menagerie's pads ride on compliant hinges) | Pads pitched 18.2 deg: flat at a 40 mm grasp, within 3 deg from 30 to 60 mm |

The close check also changed for a width-targeted close: the fingers must
stop at least 3 mm short of their target, or nothing was held.

## Gripper presets

The SG3 opens for positive finger angles; the pitched pads meet at
0.010 rad. Open 0.4 rad (132 mm), Close 0.02 rad (4 mm). The GUI's
calibrated opening uses the jaw curve measured in PyBullet with the left
finger following the right ([gap-pads.json](analysis/gap-pads.json); the
earlier source cups and flat pads alongside).

## Code identity

The pick node ran from the working tree, which also held Codex's uncommitted
timeout diagnostics in `urdf_pick_place.py`; the hashes are in each run's
`pick-node-worktree-diff.sha256`. Monitor logs and launch logs stay on the
SSD (`robot_lab_runtime/stretch-grasp-20261219`,
[hashes](results/runtime-sha256.txt)).

## Remaining

A mobile fetch that docks the base so the object lies in the arm's plane,
camera object poses (the gripper and head D435 frames exist), other objects
and widths away from 40 mm, the native MuJoCo Stretch on the same task.
