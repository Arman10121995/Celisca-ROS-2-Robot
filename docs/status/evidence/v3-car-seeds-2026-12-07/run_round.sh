#!/bin/bash
# V3: the cars' October/November mission (scripts/sim_nav_mission.sh with --max-yaw-error-deg 0: detour goal A, cancel,
# resume, near-obstacle goal B, truth within 0.30 m, heading not checked) for the Ackermann, rear-steer and
# anti-Ackermann cars on Gazebo, MuJoCo, PyBullet and Isaac: nav_obstacle with seeds 2 and 3, and nav_warehouse with
# seed 1. One lock hold per run.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v3-car-seeds-20261207; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
cell() { # sim robot map seed
  local name=$1_$2_seed$4_$3
  [ -s "$DIR/runs/$name.json" ] && return
  CHECK_ARGS="--seed $4 --max-yaw-error-deg 0" flock -w 7200 "$LOCK" timeout --signal=INT 1800 \
    bash "$HERE/scripts/sim_nav_mission.sh" "$1" "$2" "$3" "$RUN/$name.json" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/$name.json" > "$DIR/runs/$name.json"
}
for sim in ${SIMS:-gazebo mujoco pybullet isaac}; do
  for car in ackermann_car rear_steer_car anti_ackermann_car; do
    for seed in 2 3; do cell $sim $car nav_obstacle $seed; done
    cell $sim $car nav_warehouse 1
  done
done
echo ALLDONE >> "$DIR/progress.txt"
