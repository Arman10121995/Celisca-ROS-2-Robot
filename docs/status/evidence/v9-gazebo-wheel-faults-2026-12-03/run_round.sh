#!/bin/bash
# V9 wheel-odometry faults on Gazebo: the diff-drive controller's odometry is remapped inside
# the ros2_control plugin and relayed with the 12-01 wheel-bias / wheel-dropout scenarios.
# Bumperbot nav_obstacle, goal seeds 1-3, health monitor recording, one lock hold per run.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v9-gazebo-wheel-faults-20261203
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
FAULTS=$HERE/docs/status/evidence/v9-odom-imu-faults-2026-12-01
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for seed in ${SEEDS:-1 2 3}; do for cond in ${CONDITIONS:-wheel-bias wheel-dropout}; do
  out="$RUN/gazebo_${cond}_seed${seed}.json"
  [ -s "$out" ] || CHECK_ARGS="--seed $seed" flock -w 3600 "$LOCK" timeout --signal=INT 1800 \
    "$HERE/scripts/sim_nav_mission.sh" gazebo bumperbot nav_obstacle "$out" localization_health:=true \
    sensor_faults:="$FAULTS/$cond.yaml" > "$out.run.log" 2>&1
  echo "gazebo $cond seed$seed exit=$?" >> "$DIR/progress.txt"; sleep 3
done; done
echo ALLDONE >> "$DIR/progress.txt"
