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
URDF was not written for physics, so four declared lab changes come from the
Hello Robot-provided [Menagerie Stretch 3](https://github.com/google-deepmind/mujoco_menagerie/tree/main/hello_robot_stretch_3):

| Source | Lab model |
|---|---|
| wheel collisions are 0.10 m boxes | 0.0508 m-radius, 25 mm cylinders (PyBullet loads them as true cylinders) |
| base collision box reaches the floor | its bottom is raised to 13.7 mm |
| caster sphere with default friction | the same sphere, frictionless |
| fingers locked (zero limits, effort and rate) | +-0.6 rad, a 2 Nm lab servo, the left finger following the right |

The telescope's four segments (`joint_arm_l3` to `l0`, 0.13 m each) move
together under one channel. Servo gains, efforts below the URDF's 100 N/Nm
placeholders, the 0.2 m/s and 0.5 rad/s drive caps and the lab sensors
(lidar at the RPLidar frame, head D435i colour optics at 320x240, IMU at
`base_imu`) are simulation choices, not Hello Robot tuning. Home is the
stow posture (lift 0.23 m, wrist yaw 3.14 rad, wrist pitch -0.4 rad).

## Run

```bash
ros2 launch robot_lab_bringup simulated_robot.launch.py robot_model:=asset_hello_stretch3 \
    simulator:=pybullet mode:=display map_name:=nav_empty     # or simulator:=isaac
```

In the GUI choose **Hello Robot Stretch 3 (URDF)** under mobile
manipulators. **Drive** moves the base; the **Arm** column moves the lift,
telescope, wrist, head and gripper and has **Home** and **Stop**.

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

Gripper presets and grasps, camera object tasks and more navigation are not
measured yet.
