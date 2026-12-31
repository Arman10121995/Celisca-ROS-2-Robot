# Hello Robot Stretch 3 on PyBullet and Isaac (URDF, experimental)

The MuJoCo Stretch in this lab is the native Menagerie model (see
[native controls](native-controls.md)). `asset_hello_stretch3` is the
official Hello Robot URDF of the Stretch 3 for the other two backends:
[`hello-robot/stretch_urdf`](https://github.com/hello-robot/stretch_urdf)
at `c8c6e27e`, the SE3 description with the DexWrist 3 and the standard
SG3 gripper. It is under the Clear BSD License (Hello Robot Inc.; the
license grants no patent rights).

## Install

```bash
source scripts/ssd_env.sh
python3 scripts/provision_stretch_urdf.py --download
```

The provisioner checks the pinned revision and the license text, then
writes the portable URDF, a receipt (`integration.json`) and the robot
entry to the runtime store.

## What the adapter changes

The source keeps its kinematics, inertias, meshes and caster sphere. The
URDF was not written for physics, so five declared lab changes come from the
Hello Robot-provided [Menagerie Stretch 3](https://github.com/google-deepmind/mujoco_menagerie/tree/main/hello_robot_stretch_3):

| Source | Lab model |
|---|---|
| wheel collisions are 0.10 m boxes | 0.0508 m-radius, 25 mm cylinders (PyBullet loads them as true cylinders) |
| base collision box reaches the floor | its bottom is raised to 13.7 mm |
| caster sphere with default friction | the same sphere, frictionless |
| fingers locked (zero limits, effort and rate) | +-0.6 rad, a 2 Nm lab servo; the left finger a geared follower of the right (one motor drives both) |
| rounded fingertip cups (point contacts) | the Menagerie rubber pads (40 x 40 x 20 mm, friction 2), pitched 18.2 deg to lie flat at a 40 mm grasp |

The telescope's four segments (`joint_arm_l3` to `l0`, 0.13 m each) move
together under one channel. Servo gains, efforts below the URDF's 100 N/Nm
placeholders, the 0.2 m/s and 0.5 rad/s drive caps and the lab sensors
(lidar at the RPLidar frame, head D435i colour optics at 320x240, IMU at
`base_imu`) are simulation choices, not Hello Robot tuning. Home is the
stow posture (lift 0.23 m, wrist yaw 3.14 rad, wrist pitch -0.4 rad), and
the robot spawns in it: at zero the gripper points straight out beside the
base. The arm holds while the base moves faster than 0.025 m/s or
0.1 rad/s; its own swing rocks the standing base up to 0.053 rad/s.

## Run

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py robot_model:=asset_hello_stretch3 \
    simulator:=pybullet mode:=display map_name:=nav_empty     # or simulator:=isaac
```

In the GUI choose **Hello Robot Stretch 3 (URDF)** under mobile
manipulators. **Drive** moves the base; the **Arm** column moves the lift,
telescope, wrist, head and gripper and has **Home** and **Stop**. The
**Gripper** row has **Open** (0.4 rad, 132 mm between the pads), **Close**
(0.02 rad, 4 mm) and **Set opening (mm)**, converted on the measured jaw
curve.

## Pick and place

The arm reaches along the base's -y axis and the wrist adds only about 2 cm
across that plane, so the base supplies the third axis. The fetch that
docks the base for that is not written yet; the `stretch_side_reach` map
puts both tables in the arm's plane for a pick from where the robot stands:

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py robot_model:=asset_hello_stretch3 \
    simulator:=pybullet mode:=display map_name:=stretch_side_reach     # or simulator:=isaac
```

In the Arm column's pick controls choose `pickup_cube` and `place_table`.
The plan is top down from the stow posture. The pick profile
(`installed_overlays.yaml`) declares what the Stretch needs from the
shared planner: the telescope segments and second finger as followers, a
30 mm clearance from the tables on free swings, and a close to the
object's width less 4 mm rather than to the stop.

## Measured

December 19, 2026 ([receipt](../status/evidence/r59-stretch-urdf-2026-12-19/README.md)):

- **Drive** on both backends: 0.199 / 0.196 m/s straight at the 0.2 m/s
  cap, 0.498 / 0.477 rad/s in place, arcs and Stop (PyBullet / Isaac).
- **Arm through the normal GUI** on both: lift Apply, a 13 mm telescope jog
  (all four segments together), Home to the stow posture and Stop
  part-way through a lift move.
- **Nav2** (experimental, `allow_experimental_assets:=true`), one seed on
  `nav_obstacle`: Isaac passed (0.084 m and 0.141 m from the goals);
  PyBullet reached the detour goal (0.179 m) but ended 0.35 m from the
  near-obstacle goal, over the 0.30 m limit.

December 19, later ([grasp receipt](../status/evidence/r59-stretch-grasp-2026-12-19/README.md),
the model with pads and presets): drive and the arm GUI check passed again
on both; the Open/Close buttons and a 66 mm opening reached their targets;
the side-reach pick and place passed 3/3 on PyBullet (placed 3-4 mm from
the target) and 3/3 on Isaac (17-19 mm), and once more from the GUI's pick
controls on each. Nav2 seeds 1-3 on nav_obstacle passed on both (goal B
within 0.12-0.26 m of the 0.30 m limit).

## Mobile fetch

In `mobile_fetch_lab` the same pick controls run a mobile fetch: choose
`fetch_block` and `drop_table`. The base docks parallel to each table edge
with the object in the arm's plane, the telescope folds the block in for
the carry, and the base and arm never move together. The pick profile's
`mobile` block declares the arm's mount (`arm_mount`), the fold
(`carry_posture`) and a 0.01 rad docking heading tolerance; the
`stretch_side_reach` map keeps the fixed-base pick (`fixed_base_maps`).

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py robot_model:=asset_hello_stretch3 \
    simulator:=pybullet mode:=display map_name:=mobile_fetch_lab     # or simulator:=isaac
```

Measured on the final model ([receipt](../status/evidence/r59-stretch-grasp-2026-12-19/README.md)):
3/3 on PyBullet (113 s) and 3/3 on Isaac (140 s), each with outside
`/cmd_vel` and arm commands refused, and once from the GUI on each.

With Nav2 for both drive legs (Navigation mode), use the walled variant of
the lab or the open one:

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py robot_model:=asset_hello_stretch3 \
    simulator:=pybullet mode:=nav map_name:=mobile_fetch_lab_walled allow_experimental_assets:=true
python3 scripts/arm_pick_place_check.py --robot asset_hello_stretch3 --object fetch_block \
    --support drop_table --transit nav2 --probe-interlock --probe-joint joint_head_pan
```

This passed 3/3 on PyBullet (128-141 s) and 3/3 on Isaac (about 160 s).
The fetch waits until Nav2 reports active, and the loaded leg first backs
off 1.0 m along the table (`mobile.nav2_back_off`) so Nav2 starts clear of
it.

For the open lab use `map_name:=mobile_fetch_lab`. Most lidar beams hit
nothing there, so AMCL loads its own settings for this robot and map
(`robot_lab_localization/config/robots/asset_hello_stretch3/mobile_fetch_lab.yaml`).
With camera poses (below) this passed 3/3 on PyBullet (139-142 s) and 3/3
on Isaac (164-169 s), with AMCL within 53 mm. Docking at the tables steers by the
simulator's pose in both labs.

For the block pose from the head camera instead of the simulator, add
`--pose-source rgbd` (or choose the camera source in the GUI's pick
controls). After docking, the head turns to the profile's `look` pose and
the grasp waits for three RGB-D fits within 10 mm of their median. This passed 3/3
on PyBullet and 3/3 on Isaac, and once on each with Nav2 in the walled lab.
The estimate was within 2.2 mm of the block.

The carry can slide the block in the jaws (7-10 mm in two December 20
PyBullet runs). So in camera mode the Stretch 3 now measures the held block
again at the drop table, with its gripper D405, before it plans the place
(`pick_place.held_look`). The D405 is the PyBullet and Isaac wrist camera
(`/wrist_camera/...`), rendered only during that phase. The grasp sits
35 mm above the block's centre so the D405 sees the block's whole top face.
Measured ([receipt](../status/evidence/r59-stretch-held-look-2026-12-20/README.md)):
3/3 on PyBullet and 3/3 on Isaac, and once on Isaac with Nav2. The held fit
was 0.6-2.2 mm from the block and the place 0.4-4.2 mm from the plan.
PyBullet's fit sits about 2 mm off along the jaws. Other objects are not
measured yet.

To carry the block over uneven ground, use `map_name:=mobile_fetch_lab_uneven`
in Display mode. The floor between the tables is up to 35 mm high and 4
degrees steep. This passed 4/4 on PyBullet and 4/4 on Isaac
([receipt](../status/evidence/r59-uneven-fetch-2026-12-25/README.md)).
The profile's `max_direct_terrain_slope_deg` is the steepest ground the
robot may cross; a steeper route is refused before the pick.

With `mode:=nav` Nav2 drives between the tables. That passed 3/3 on PyBullet
and 3/3 on Isaac ([receipt](../status/evidence/r59-uneven-nav2-2026-12-25/README.md)).
The robot asks Nav2 for its paths first and refuses if one crosses ground
steeper than the limit. A new nearly empty map needs its own AMCL file, like
`mobile_fetch_lab_uneven.yaml` next to the open lab's.

To carry the block through a door, use `mode:=nav` with
`map_name:=mobile_fetch_lab_rooms`. The drop table stands in a second room
behind a 1.0 m doorway. This passed 2 of 3 rounds each on PyBullet and Isaac;
in the other two the robot stopped in front of the door
([results](../status/evidence/r59-rooms-fetch-2026-12-26/README.md)).
After the controller change, both [PyBullet](../status/evidence/r59-loaded-passage-2026-12-29/passage-stretch3-pybullet.json)
and [Isaac](../status/evidence/r59-loaded-passage-2026-12-29/passage-stretch3-isaac.json)
completed the loaded crossing, direct docking and withdrawal. Select
**Navigation** and **RGB-D camera** for these trials. Docking still uses
simulator poses. See the [doorway walkthrough](tiago.md#carry-a-block-through-a-doorway)
for the shared Nav2 handoff checks.
