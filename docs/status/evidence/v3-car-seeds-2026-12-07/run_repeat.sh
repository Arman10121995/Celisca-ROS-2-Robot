#!/bin/bash
# V3: the one failed cell (MuJoCo rear-steer car, nav_warehouse seed 1, goal B aborted after RPP collision stops)
# repeated twice with the same mission.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v3-car-seeds-20261207; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for rep in 2 3; do name=mujoco_rear_steer_car_seed1_nav_warehouse_repeat$rep
  CHECK_ARGS="--seed 1 --max-yaw-error-deg 0" flock -w 14400 "$LOCK" timeout --signal=INT 1800 \
    bash "$HERE/scripts/sim_nav_mission.sh" mujoco rear_steer_car nav_warehouse "$RUN/$name.json" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/$name.json" > "$DIR/runs/$name.json"
done
echo REPEATDONE >> "$DIR/progress.txt"
