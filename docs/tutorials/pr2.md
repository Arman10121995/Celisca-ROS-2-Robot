# Willow Garage PR2 in Robot Lab

The PR2 has two arms, a lifting torso and a base on four steered casters. It
can drive in any direction without turning first. Control is **experimental**.
Driving passed on MuJoCo, PyBullet and Isaac. Navigation passed 3 of 3 missions
on MuJoCo and PyBullet and 2 of 3 in the newest round on Isaac. There the base
can stand still for some seconds while its casters turn, and it turns slowly on
the spot ([fix queued for a test](../status/evidence/r36-pr2-casters-2026-12-27/README.md)).
All 20 lab joints follow their commands
([results](../status/evidence/r36-pr2-drive-2026-12-26/README.md)).

## Install

```bash
source scripts/ssd_env.sh
python3 scripts/provision_pr2_drive.py --download
```

The source repository states no license. Check that you may use the model
before you share it.

## Run

In **Launch**, choose **Mobile manipulators → Dual arm on mobile base → PR2**,
the driven base variant, a simulator (MuJoCo, PyBullet or Isaac) and
`nav_empty`. Or use a terminal:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch robot_lab_bringup simulated_robot.launch.py \
  robot_model:=asset_pr2_drive simulator:=mujoco \
  map_name:=nav_empty mode:=display gui:=true
```

- **Drive:** open **Drive & limits** and enable keyboard input. W/S drives and
  A/D turns. **Strafe L** and **Strafe R** move the robot sideways. The lab
  caps are 0.3 m/s and 0.4 rad/s.
- **Arms, torso and head:** use the **Arm** panel. The robot starts with both
  arms folded. To unfold the left arm, set shoulder pan 0.6, shoulder lift 0.4,
  upper arm roll 0, elbow −1.2 and wrist −0.8. For the right arm use −0.6 for
  the pan. The arms do not touch the robot on this path. No check stops you on
  other paths.
- **Navigation:** use `mode:=nav` on a map with a saved floor plan, for example
  `nav_obstacle`. The planner assumes folded arms, so fold them before you send
  a goal.

## Limits

- After a change of direction the robot waits up to 0.8 s while its casters turn.
- The shoulder lift joints get 80 N·m instead of the motor's 30 N·m. The extra
  torque stands for the springs that carry the arms on the real robot.
- No pick-and-place task has been set up for this robot.
- Gazebo is not supported for this model.
- `asset_pr2` is the same robot with a fixed base. Its shoulders keep the
  30 N·m limit, so they cannot hold an arm stretched forward. All its joints
  passed on PyBullet; MuJoCo and Isaac failed and are
  [queued again after a fix](../status/evidence/r36-lab-servos-2026-12-26/README.md).
