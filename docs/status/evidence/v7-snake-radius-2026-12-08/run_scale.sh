#!/bin/bash
# lab_snake odometry distance against truth on PyBullet: the drive probe (40 s of simulation) straight at 0.08 m/s and
# turning (0.08 m/s, 0.1 rad/s). Usage: run_scale.sh <tag>.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v7-snake-radius-20261208/scale; mkdir -p "$RUN"
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for case in "0.0 straight" "0.1 turn"; do
  set -- $case
  out=$RUN/$TAG-$2; [ -s "$out/result.json" ] && continue
  GAIT_CASE_DIRECTORY=$out GAIT_BACKEND=pybullet GAIT_ROBOT=lab_snake GAIT_SPEED=0.08 GAIT_YAW=$1 GAIT_WALK_S=40 GAIT_WALL_BUDGET=400 \
    flock -w 7200 "$LOCK" timeout --signal=INT 500 python3 "$DIR/snake_odometry_probe.py" > "$out.txt" 2>&1
  echo "scale-$TAG-$2 exit=$?" >> "$DIR/progress.txt"
done
