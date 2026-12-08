#!/bin/bash
# V3: the November 21 4WS/mecanum mission (scripts/sim_nav_mission.sh, --robot-radius 0.35: detour goal A, cancel,
# resume, near-obstacle goal B, truth within 0.30 m and 15 deg) on more maps: nav_warehouse seed 1 and nav_obstacle
# seed 2, four steering patterns and the mecanum car, on Gazebo, MuJoCo, PyBullet and Isaac. One lock hold per run.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v3-4ws-maps-20261208; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
cell() { # sim pattern map seed
  local name=$1_$2_seed$4_$3 robot=four_wheel_steer_car extra=steering_mode:=$2
  [ "$2" = mecanum ] && robot=mecanum_car && extra=
  [ -s "$DIR/runs/$name.json" ] && return
  CHECK_ARGS="--seed $4 --robot-radius 0.35" flock -w 7200 "$LOCK" timeout --signal=INT 1800 \
    bash "$HERE/scripts/sim_nav_mission.sh" "$1" "$robot" "$3" "$RUN/$name.json" $extra > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress.txt"
  [ -s "$RUN/$name.json" ] && sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/$name.json" > "$DIR/runs/$name.json"
  sleep 3
}
for sim in ${SIMS:-gazebo mujoco pybullet isaac}; do
  for pattern in ackermann in_phase crab pivot mecanum; do
    cell $sim $pattern nav_warehouse 1
    cell $sim $pattern nav_obstacle 2
  done
done
echo ALLDONE >> "$DIR/progress.txt"
