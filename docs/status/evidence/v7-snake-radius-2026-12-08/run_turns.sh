#!/bin/bash
# lab_snake turning radius on MuJoCo nav_empty: constant /key_vel commands for 40 s of simulation (snake_odometry_probe.py,
# copied from the November 20 round). Radius = travelled path / heading turned, by truth.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v7-snake-radius-20261208; mkdir -p "$RUN"
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for case in "0.08 0.1 full" "0.08 0.05 halfyaw" "0.04 0.1 halfspeed" "0.08 -0.1 right"; do
  set -- $case
  [ -s "$RUN/$3/result.json" ] && continue
  GAIT_CASE_DIRECTORY=$RUN/$3 GAIT_BACKEND=mujoco GAIT_ROBOT=lab_snake GAIT_SPEED=$1 GAIT_YAW=$2 GAIT_WALK_S=40 GAIT_WALL_BUDGET=300 \
    flock -w 7200 "$LOCK" timeout --signal=INT 400 python3 "$DIR/snake_odometry_probe.py" > "$RUN/$3.txt" 2>&1
  echo "$3 exit=$?" >> "$DIR/progress.txt"
done
echo ALLDONE >> "$DIR/progress.txt"
