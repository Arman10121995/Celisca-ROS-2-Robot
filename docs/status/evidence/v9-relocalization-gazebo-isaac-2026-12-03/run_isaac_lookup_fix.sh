#!/bin/bash
# V9: Isaac gyro-bias with relocalization again after the health node's TF lookup fix (judge the newest of the last
# 30 scans whose estimate is already known). Bumperbot nav_obstacle, odometry_source:=wheels, seeds 1-3.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v9-relocalization-gazebo-isaac-20261203/lookup-fix
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
ODOM=$HERE/docs/status/evidence/v9-odom-imu-faults-2026-12-01; LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for seed in 1 2 3; do
  out="$RUN/isaac_gyro-bias_seed${seed}.json"
  [ -s "$out" ] || CHECK_ARGS="--seed $seed" flock -w 3600 "$LOCK" timeout --signal=INT 1800 \
    "$HERE/scripts/sim_nav_mission.sh" isaac bumperbot nav_obstacle "$out" localization_relocalize:=true odometry_source:=wheels \
    sensor_faults:="$ODOM/gyro-bias.yaml" > "$out.run.log" 2>&1
  echo "isaac gyro-bias seed$seed exit=$?" >> "$DIR/progress-lookup-fix.txt"; sleep 3
done
echo ALLDONE >> "$DIR/progress-lookup-fix.txt"
