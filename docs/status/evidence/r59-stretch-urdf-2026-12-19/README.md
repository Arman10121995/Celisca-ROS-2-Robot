# R5.9: the Hello Robot Stretch 3 on PyBullet and Isaac (December 19, 2026)

**Status: implemented, experimental.** Code at `778b0bdf`; model
`asset_hello_stretch3` `2563300b…` ([receipt](results/model-integration.json)).
The MuJoCo Stretch stays the native Menagerie model; this is the first
Stretch on the other backends.

## Source

[`hello-robot/stretch_urdf`](https://github.com/hello-robot/stretch_urdf) at
`c8c6e27e`, `stretch_urdf/SE3/stretch_description_SE3_eoa_wrist_dw3_tool_sg3.urdf`
(Stretch 3, DexWrist 3, SG3 gripper), 24.79 kg. The Clear BSD License,
Copyright (c) 2021-2024 Hello Robot Inc.; it grants no patent rights. The
provisioner checks the pinned revision and the license text.

## Why the source URDF needed lab changes

The URDF describes the robot for visualisation, not physics:

| Source | Effect | Lab change (from the Hello Robot-provided Menagerie Stretch 3) |
|---|---|---|
| wheel collisions are 0.10 m boxes (36-vertex meshes) | a box cannot roll | 0.0508 m-radius, 25 mm cylinders inward of each wheel frame |
| base collision box reaches z = 0 | the base drags on the floor | bottom raised to 13.7 mm (Menagerie casterless base) |
| caster sphere with default friction | drags sideways in turns | frictionless (Menagerie caster contact) |
| finger joints limited to 0, effort 0, rate 0 | the gripper cannot move | +-0.6 rad (Menagerie range), 2 Nm lab servo, left follows right |
| 35 visual colours named "", head D435i as Collada with an unnamed material | Isaac's URDF converter refuses to import the robot | colours named after their link; the D435i drawn as its collision box |

Unchanged: kinematics, inertias, visual meshes, the caster sphere and the
source's 21.75 wheel joint damping (the PyBullet spawner caps it at its
stability bound, as for every robot). Declared lab choices: servos below the
URDF's 100 N/Nm placeholders (lift and telescope 100 N, wrist 10 Nm, head
5 Nm), the four telescope segments following `joint_arm_l3`, drive caps
0.2 m/s and 0.5 rad/s with 6 Nm wheels and the stretch_body wheel diameter
0.1016 m and separation 0.3153 m, lab lidar/RGB-D/IMU, Home = the stow
posture (lift 0.23 m, wrist yaw 3.14 rad, pitch -0.4 rad).

**PyBullet cylinders.** Bullet turns URDF cylinders into faceted convex
hulls unless the robot is loaded with `URDF_USE_IMPLICIT_CYLINDER`. On the
Stretch's small wheels the facets yawed the base 19.1 deg over 0.76 m of
straight drive; with true cylinders, 0.3 deg over 0.887 m (bare PyBullet,
[faceted](analysis/probe-faceted.json), [implicit](analysis/probe-implicit.json)).
The spawner gained the opt-in drive key `pybullet_implicit_cylinders`;
other robots are unchanged.

## Measured (nav_empty, nav_obstacle; truth from `/odom/ground_truth`)

**Drive** (`scripts/sim_drive_check.sh`, Display): commands above the caps
are capped.

| Phase (command) | PyBullet | Isaac |
|---|---|---|
| straight (0.4 m/s) | 0.199 m/s, yaw rate -0.001 | 0.196 m/s, 0.014 |
| left arc (0.4, 0.5) | 0.172 m/s, 0.510 rad/s | 0.169, 0.487 |
| right arc (0.4, -0.5) | 0.164, -0.441 | 0.171, -0.410 |
| reverse left (-0.3, 0.3) | -0.157, 0.263 | -0.161, 0.253 |
| spin in place (1.0 rad/s) | 0.498 rad/s, 9 mm travel | 0.477 rad/s, 0 |
| stop | 0.001 m/s | 0 |

[PyBullet](results/pybullet-drive.json) · [Isaac](results/isaac-drive.json)

**Arm through the normal GUI** (`scripts/qualify_urdf_arm_gui.py`, the Arm
column's own widgets, judged on measured joint state): **passed on both.**

| Step | PyBullet | Isaac |
|---|---|---|
| lift Apply 0.5 m | within 0.03 m after 6.1 s | after 8.8 s |
| telescope Jog +13 mm (all four segments) | 11.7 mm each | 10.7-10.9 mm |
| Home (stow posture) | lift 0.230, yaw 3.12, pitch -0.400 | 0.230, 3.11, -0.401 |
| Stop during a lift move to 1.1 m | held at 0.295 m, drift 0 | 0.264 m, 0.6 mm |

[PyBullet report](results/pybullet-arm-gui/report.json) ·
[Isaac report](results/isaac-arm-gui/report.json) (screenshots alongside).

**Nav2 mission** (`scripts/sim_nav_mission.sh … allow_experimental_assets:=true`,
seed 1, `--base base_link --robot-radius 0.34`; detour goal A, cancel and
stop, resume, near-obstacle goal B; pass within 0.30 m by truth):

| | PyBullet | Isaac |
|---|---|---|
| cancel: stopped after | 0.40 s | 0.30 s |
| goal A (6.2 m path, detour) | 0.179 m | 0.084 m |
| goal B (near obstacle) | **0.350 m (fail)**; estimate 0.202 m | 0.141 m |
| mission | **failed** | passed |

[PyBullet](results/pybullet-nav.json) · [Isaac](results/isaac-nav.json). On
PyBullet Nav2 stopped within its goal tolerance of its own estimate, which was
0.15 m off truth at goal B.

## Diagnosis notes

- The first bare-PyBullet drive probe threw the robot over. It applied the
  source wheel damping without the spawner's stability cap (21.75 N m s on a
  5e-5 kg m² wheel); a hand-written base with the same geometry drove
  correctly ([minimal base](analysis/minimal-base-drive.txt),
  [scripts](analysis/)). The real stack caps it; the faceted wheels remained.
- [Superseded attempts](superseded/NOTE.txt): Isaac import failures, the
  first GUI check (a revolute-arm jog step) and a nav launch without the
  experimental opt-in.

## Remaining

Gripper open/close presets and grasps, the head camera's object pipeline,
more Nav2 seeds and maps, PyBullet localization at goal B, and the native
MuJoCo and URDF variants compared on the same task.

**Later the same day:** the gripper got Open/Close presets, Menagerie rubber
pads and a geared second finger, and a side-reach pick and place passed 3/3
on each backend; drive and this arm check passed again on that model
([grasp receipt](../r59-stretch-grasp-2026-12-19/README.md)). The
measurements above are for `2563300b…` and stay as measured.

Runtime traces and TF bags stay on the SSD
(`robot_lab_runtime/stretch-urdf-20261219`, [hashes](results/runtime-sha256.txt)).
