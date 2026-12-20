# R5.9: Stretch 3 gripper, side-reach pick and place and mobile fetch (December 19, 2026)

**Status: implemented, experimental.** Model `asset_hello_stretch3` at
contract identity `409ce138…` (description `1b29310b…` in the receipts). In
Display mode, with straight legs steered by simulator truth:

- a fixed-base pick and place on the new `stretch_side_reach` map passed
  **3/3 on PyBullet and 3/3 on Isaac**;
- the mobile fetch in `mobile_fetch_lab` (dock, pick, carry, place,
  withdraw) passed **3/3 on PyBullet and 3/3 on Isaac**, with both
  base/arm interlock probes;
- each ran once more from the GUI's own pick controls on each backend.

This follows the [Stretch 3 URDF port](../r59-stretch-urdf-2026-12-19/README.md).
Results on the intermediate identity `ad66dc67…` (before the fetch work)
are in [results/earlier-identity-ad66dc67](results/earlier-identity-ad66dc67/).

## The task

The Stretch's arm is a lift and a telescope that reach along the base's -y
axis; the wrist adds only about 2 cm across that plane
([IK probe](analysis/ik_line.py)). Its own base supplies the missing axis.
The fixed-base pick stands the robot at the origin with both tables in the
arm's plane; the mobile fetch docks the base parallel to each table edge.

- `stretch_side_reach`: pickup and place tables, 0.3 x 0.14 m with tops at
  0.60 m, centred at y -0.40 and -0.58 (the tool reaches y -0.64); a loose
  40 mm, 50 g cube on the pickup table. PyBullet and Isaac.
- The pick is planned top-down by `robot_lab_mujoco.arm_pick_place` from the
  stow posture: lift, telescope, wrist yaw, pitch and roll
  (`installed_overlays.yaml`, `asset_hello_stretch3.pick_place`).
- Run with `run_case.sh <simulator> <label>` (the request checker plus a
  20 Hz articulation monitor); `queue.sh` runs several.

## Side-reach pick and place (final model)

| Run | Time | Close (finger, rad) | Cube shift at close | Rise / drift | Placed from the target centre |
|---|---|---|---|---|---|
| PyBullet 1 | 34.7 s | 0.114 | 1.0 mm | 100.0 / 1.0 mm | 3.1 mm |
| PyBullet 2 | 34.7 s | 0.114 | 1.0 mm | 100.0 / 1.0 mm | 3.1 mm |
| PyBullet 3 | 34.8 s | 0.114 | 1.0 mm | 100.0 / 1.0 mm | 3.7 mm |
| Isaac 1 | 42.3 s | 0.118 | 0.8 mm | 99.8 / 2.2 mm | 17.5 mm |
| Isaac 2 | 42.7 s | 0.118 | 1.3 mm | 100.3 / 1.0 mm | 19.3 mm |
| Isaac 3 | 43.1 s | 0.118 | 1.3 mm | 100.0 / 0.5 mm | 19.6 mm |

Every run placed the cube on the place table, level and still, judged by
simulator truth ([results](results/)). The Isaac placement offset is along
x: Isaac's measured tool sits about 10 mm from the kinematic estimate there
(`tcp_truth` in the receipts).

## Mobile fetch ([fetch/](results/fetch/), `run_fetch.sh`, `fetch_queue.sh`)

`mobile_fetch_lab`: `fetch_block` (40 x 40 x 150 mm) 0.15 m inside the
pickup table's edge, carried to `drop_table`. The base docks parallel to
each edge (`arm_mount`), picks top-down, retracts the telescope
(`stow_for_carry`), backs off, drives to the drop table, places and
withdraws. `arm_pick_place_check.py --probe-interlock --probe-joint
joint_head_pan` also sends `/cmd_vel` while the arm moves to the object
(the base must stay) and an arm target while the base carries (it must be
refused).

| Run | Time | Rise | Fold drift | Carry drift | Placed from the place point | Base moved under `/cmd_vel` | Arm target in carry |
|---|---|---|---|---|---|---|---|
| PyBullet 1 | 112.9 s | 100.2 mm | 1.7 mm | 13.6 mm | 1.3 mm | 0.7 mm | rejected, 0 rad |
| PyBullet 2 | 113.4 s | 100.2 mm | 2.0 mm | 13.6 mm | 1.4 mm | 0.7 mm | rejected, 0 rad |
| PyBullet 3 | 112.7 s | 100.2 mm | 1.8 mm | 13.5 mm | 1.0 mm | 0.6 mm | rejected, 0 rad |
| Isaac 1 | 139.1 s | 100.1 mm | 5.0 mm | 6.8 mm | 0.8 mm | 1.4 mm | rejected, 0 rad |
| Isaac 2 | 141.2 s | 100.5 mm | 5.0 mm | 6.5 mm | 0.7 mm | 1.7 mm | rejected, 0 rad |
| Isaac 3 | 140.2 s | 100.2 mm | 3.6 mm | 6.8 mm | 0.3 mm | 1.5 mm | rejected, 0.1 mrad |

All six withdrew with the block resting on the drop table (carry drift
limit 30 mm, base limit 10 mm). The place point is moved along the edge
into the arm's measured plane after docking (`place_xy_planned` and
`place_xy` in the receipts).

## Drive and the normal GUI on the final model ([checks](results/checks/))

| Check | PyBullet | Isaac |
|---|---|---|
| Drive (`sim_drive_check.sh`, nav_empty): straight / spin in place | 0.199 m/s / 0.498 rad/s | 0.198 m/s / 0.481 rad/s |
| Arm GUI (`qualify_urdf_arm_gui.py`): lift Apply, telescope jog, Home, Stop | passed (Stop held 0.307 m, drift 0) | passed (0.275 m, 0.6 mm) |
| Gripper buttons (`--gripper-presets`): Open 0.4, Close 0.02 rad | both fingers on target, skew 0 | skew at most 0.15 mrad |
| Calibrated opening 66 mm | 66.0 mm | 66.0 mm |
| GUI pick and place (`--pick-place pickup_cube place_table`, stretch_side_reach) | placed, 36.2 s | placed, 49.7 s |
| GUI mobile fetch (`--pick-place fetch_block drop_table`, mobile_fetch_lab) | placed, 114.4 s | placed, 171.4 s |

The first Isaac GUI fetch did not launch: the registry listed
`mobile_fetch_lab` for MuJoCo and PyBullet only, although Isaac runs it
(these fetches; the TIAGo's Isaac Navigation fetch). The entry now lists
Isaac.

## Nav2 ([nav/](results/nav/), `nav.sh`; identity `ad66dc67…`)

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

The mobile fetch added ([superseded/fetch](superseded/fetch/)):

| Failure | Cause | Change |
|---|---|---|
| The planner placed the base facing the table | A side arm needs the base parallel to the edge | `mobile.arm_mount: [-0.0206, 0, -pi/2]`: the standoff places the arm's reach frame, the base follows |
| The carry was refused (0.29 m from the table, carry radius 0.30) | The extended arm reaches 0.5 m sideways | `carry_posture: {joint_arm_l3: 0}` folds the block to 0.17 m after the lift (`stow_for_carry`, judged like the lift); reach 0.47 → 0.50 m |
| The interlock probe never commanded the arm | It used TIAGo's `head_1_joint` | `--probe-joint` |
| On Isaac the block slid 3 cm down the pads during the carry | While the base drives the arm holds, and a held grip keeps only `grip_hold_squeeze` (default 0.005 rad: 0.75 Nm) | `grip_hold_squeeze: 0.012` (1.8 Nm) |
| No IK above the drop table (Isaac) | Docked heading within 1.7 deg, which a 0.5 m side reach turns into 15 mm | `dock_yaw_tolerance: 0.01` rad; the place point moves into the measured arm plane |
| The carry never moved (Isaac) | Holding the block 3 mm off-centre, the fingers split 0.015 rad, past the 0.01 coupling limit that inhibits the base | A declared per-coupling `tolerance` (default 0.01, at most 0.05): 0.03 rad for the Stretch fingers |

## Gripper presets

The SG3 opens for positive finger angles; the pitched pads meet at
0.010 rad. Open 0.4 rad (132 mm), Close 0.02 rad (4 mm). The GUI's
calibrated opening uses the jaw curve measured in PyBullet with the left
finger following the right ([gap-pads.json](analysis/gap-pads.json); the
earlier source cups and flat pads alongside).

## Code identity

The pick node ran from the working tree, which also held Codex's uncommitted
timeout diagnostics in `urdf_pick_place.py`; the hashes are in each run's
`pick-node-worktree-diff.sha256`. Each run's `report.json` holds the
node's receipt under `result` (stages, trace, plan). Monitor logs and launch logs stay on the
SSD (`robot_lab_runtime/stretch-grasp-20261219`,
[hashes](results/runtime-sha256.txt)).

## Nav2 transit in a walled lab: 3/3 PyBullet, 3/3 Isaac ([results/fetch-nav2-walled](results/fetch-nav2-walled/))

The same fetch in Navigation mode with `--transit nav2` and both
interlock probes, in `mobile_fetch_lab_walled`: the fetch lab's tables
and block unchanged inside a 5.2 x 5.6 m room with a pillar and a
cabinet (`scripts/generate_mobile_fetch_lab_walled.py`, world, grid and
MJCF generated together). Both drive legs are Nav2 actions. The node
hands over to direct docking 0.15 m from the run-up point by AMCL, or
Nav2 arrives first (status 4). Node file `41c7651f` (HEAD `56b91502`,
no worktree diff); [queue](walled_queue.sh), [runner](run_fetch_mode.sh).

| Run | AMCL error at handover (pick, carry) | Max carry drift | Placed vs plan (block centre, plan rounded to 1 mm) | Release shift | Task |
|---|---|---|---|---|---|
| PyBullet 1 | 0.068, 0.020 m | 19.2 mm | 5.9 mm | 0.0 mm | 128 s |
| PyBullet 2 | 0.057, 0.024 m | 17.4 mm | 0.9 mm | 0.0 mm | 128 s |
| PyBullet 3 | 0.025, 0.070 m | 17.9 mm | 0.8 mm | 0.0 mm | 141 s |
| Isaac 1 | 0.016 (arrived), 0.026 m | 7.8 mm | 0.4 mm | 0.01 mm | 160 s |
| Isaac 2 | 0.044, 0.023 m (arrived) | 7.2 mm | 1.5 mm | 0.01 mm | 159 s |
| Isaac 3 | 0.050, 0.010 m (arrived) | 8.6 mm | 1.0 mm | 0.01 mm | 160 s |

Every run kept the base still in arm phases (at most 0.011 m/s; up to 4
drive ticks overlapped a measured articulation move on Isaac, none at
speed), refused `cmd_vel` while the arm moved and refused an arm target
during the loaded carry. Two changes were needed, each found by a run
([superseded/fetch-nav2-walled](superseded/fetch-nav2-walled/)):

- **Loaded start too close to the table.** The Stretch's reverse
  back-off runs along the table edge, so the 0.6 m default left the
  base 0.36 m from the pickup corner. Smac 2D refuses a start within the
  footprint's inscribed radius (0.30 m), and a 0.14 m AMCL error put it
  there; the recovery spin then met the table. `mobile.nav2_back_off`
  (Stretch 1.0 m) lengthens only the loaded Nav2 leg's back-off; straight
  transit keeps `back_off`.
- **Goal before Nav2 was active (Isaac 0/3).** `navigate_to_pose` exists
  while bt_navigator is still inactive, and Isaac's start let the fetch
  send its goal then; it was rejected in 0.17 s. The node now reports
  `nav2_available` and accepts `transit: nav2` only after
  `lifecycle_manager_navigation/is_active`; the CLI waits for it and the
  GUI already did. Three PyBullet passes before this gate are kept in
  [node-before-ready-gate](results/fetch-nav2-walled/node-before-ready-gate/).

### Open lab: attempted, not passed ([superseded/fetch-nav2](superseded/fetch-nav2/))

Two PyBullet Navigation-mode fetches in `mobile_fetch_lab` ended on the
first leg: Nav2's planner refused every plan, "Starting point in lethal
space", with AMCL 0.31 and 0.35 m off truth. `mobile_fetch_lab` has no
walls: at rest 513 of the Stretch's 640 lidar beams return nothing
([scan](analysis/scan-mobile-fetch-lab-at-rest.json)), so AMCL has only the
two tables to match, and the drifted estimate puts the base inside a
table's inflation. A longer run-up (1.0 m, tried and reverted) did not
help. The open lab stays unchanged for the TIAGo and F100 evidence.

## Camera object poses: 3/3 PyBullet, 3/3 Isaac, and with Nav2 on each ([results/fetch-rgbd](results/fetch-rgbd/))

December 20. The same fetch with `--pose-source rgbd`: after docking, a
`look` phase points the head D435i at the pickup table and fits the block in
three consecutive RGB-D frames (`rgbd_boxes.yaml` of the fetch lab). The
grasp is planned from that estimate and the place from the grasp-time
offset carried by the measured arm. Truth still picks the table and
standoff and judges every stage. The only profile change is the head pose,
`look: {joint_head_pan: -1.62, joint_head_tilt: -0.99}`, solved on the URDF
so the colour frame's axis points within 0.1 deg of a docked object 0.84 m
away. [Queue](rgbd_queue.sh), [runner](run_fetch_rgbd.sh).

| Run | Camera error | Spread of 3 | Frames (rejected) | Look | Placed vs plan | Task |
|---|---|---|---|---|---|---|
| PyBullet 1 | 0.5 mm | 0.05 mm | 3 (0) | 10.3 s | 1.4 mm | 266 s |
| PyBullet 2 | 0.5 mm | 0.05 mm | 3 (0) | 10.0 s | 2.2 mm | 264 s |
| PyBullet 3 | 1.4 mm | 0.06 mm | 3 (0) | 9.9 s | 10.2 mm | 280 s |
| Isaac 1 | 1.2 mm | 1.08 mm | 7 (2) | 8.4 s | 1.5 mm | 153 s |
| Isaac 2 | 2.1 mm | 0.87 mm | 6 (3) | 7.5 s | 1.8 mm | 148 s |
| Isaac 3 | 2.1 mm | 2.81 mm | 4 (1) | 9.2 s | 1.9 mm | 152 s |
| PyBullet, walled lab, Nav2 | 1.2 mm | 0.06 mm | 3 (0) | 11.4 s | 7.7 mm | 340 s |
| Isaac, walled lab, Nav2 | 1.2 mm | 1.17 mm | 18 (5) | 12.3 s | 2.2 mm | 171 s |

Every run kept the base still in arm phases (at most 0.014 m/s; up to 5
drive ticks overlapped a measured articulation move on Isaac), refused
`cmd_vel` while the arm moved and an arm target during the loaded carry,
and verified withdrawal. Isaac rejected some frames ("visible rectangle
does not match known box dimensions") before three agreed.

- **Placement.** Camera mode does not re-measure the block in the jaws.
  In PyBullet 3 and the walled PyBullet run the block sat 7-10 mm off the
  tool along the base's forward axis at the place, so it landed that far
  from the plan, well inside the table. Truth-pose fetches stay within
  6 mm.
- **The Isaac block slides as the jaws close** (17-28 mm in the table
  plane, here and in every truth-pose Isaac fetch; under 1 mm on
  PyBullet). The grip holds it and the measured-arm place absorbs it.
- **Rendering halved PyBullet's speed.** PyBullet and Isaac render the
  camera only for subscribers, and the pick node subscribed for its whole
  life once a profile had a `look` pose. Every PyBullet Stretch fetch,
  camera or truth, ran 2.3x slower (the table's 264-340 s). The node now
  subscribes only during a look phase (`c325905f`). On that node: PyBullet
  camera fetch 124 s (0.6 mm, placed 1.9 mm), Isaac 149 s (2.2 mm, 2.3 mm)
  and a truth-pose PyBullet fetch 113.5 s, the same as before the look pose
  ([lazy-camera](results/fetch-rgbd/lazy-camera/)).

**Source identity.** Codex edited the pick node while these ran. Each run
records the node file's sha256; every change outside the Stretch's own is
gated on F100-only keys (`steady_nav_timer`, `align_live_grasp`) or tightens
a tool-pose validity check.

- PyBullet 1: node `41c7651f` (HEAD `24e3f71b`), with the look line not yet
  committed.
- PyBullet 2: node `5a6ebb08` (HEAD `e0a6cb07`, node clean).
- The other six: node `360d2bb1`, which is `e0a6cb07` plus Codex's staged
  change ([diff](results/fetch-rgbd/pick-node-360d2bb1-vs-e0a6cb07.diff)).
  The runner's `git diff` did not see staged changes. It now records
  `git diff HEAD`.
- The lazy-camera runs: node `5106c536`, which is `c325905f` plus the same
  staged change (`pick-node-vs-head.diff` in each).

## Remaining

Nav2 transit in the open fetch lab (localization), re-measuring the carried
block before the place in camera mode (the gripper D405 frame exists), other
objects and widths away from 40 mm, and the native MuJoCo Stretch on the
same task.

**Update (2026-12-20).** Camera fetches now measure the carried block with
the gripper D405 before the place
([held look](../r59-stretch-held-look-2026-12-20/README.md)). The
measurements above are unchanged.
