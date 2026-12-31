# Halodi EVE R3 in Robot Lab

EVE R3 is a humanoid upper body on a wheeled base. It stands on two driven
wheels and a rear ball, so you can drive it like any other wheeled robot.
Control is **experimental**. Driving, navigation and arm moves work on MuJoCo
and PyBullet. **Do not use Isaac for this robot yet:** it failed its arm, drive
and navigation checks there. A setting that lets it stand still is found, but
the checks have not been repeated with it
([results](../status/evidence/r36-eve-2026-12-26/README.md)).

## Install

```bash
source scripts/ssd_env.sh
python3 scripts/provision_eve_r3.py --download
```

## Run

In **Launch**, choose **Mobile manipulators → Dual arm on mobile base → Halodi EVE R3**,
the driven base variant, a simulator (MuJoCo or PyBullet) and `nav_empty`. Or use a terminal:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch robot_lab_bringup simulated_robot.launch.py \
  robot_model:=asset_halodi_eve_r3_drive simulator:=mujoco \
  map_name:=nav_empty mode:=display gui:=true
```

- **Drive:** open **Drive & limits**, enable keyboard input and hold W/S or
  A/D. The lab caps are 0.2 m/s and 0.4 rad/s.
- **Arms, neck and lift:** use the **Arm** panel. `j_knee_y` raises and lowers
  the torso. The hip and ankle pitch follow it, so the torso stays upright.
  You cannot command them separately, because leaning can tip the robot over.
- **Navigation:** use `mode:=nav` on a map with a saved floor plan, for example
  `nav_obstacle`.

## Limits

- The motor torques and speeds are lab values. Halodi's file declares none.
- The arms end at the palms. There are no hands, so EVE cannot grasp.
- Only the base, the torso box, the wheels and the ball touch things. The
  arms, leg and head pass through obstacles, so keep the arms close to the
  body when you drive.
- Gazebo is not supported for this model.
