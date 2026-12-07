#!/bin/bash
# V4: the legged Nav2 mission (nav_obstacle, goals within 0.30 m of truth, heading unchecked; the 11-22/12-03 protocol)
# with the yaw-rate trim on, to check it does not regress navigation: A1 on MuJoCo and Isaac, Go2 on Gazebo, MuJoCo
# and Isaac, B2 on MuJoCo, seeds 1-3.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v4-legged-motion-20261207/nav; mkdir -p "$RUN" "$DIR/nav"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
cell() { # sim robot seed
  local name=${1}_${2}_seed${3}_nav_obstacle
  [ -s "$DIR/nav/$name.json" ] && return
  CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $3" flock -w 14400 "$LOCK" \
    timeout --signal=INT 1800 "$HERE/scripts/sim_nav_mission.sh" "$1" "$2" nav_obstacle "$RUN/$name.json" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress-nav.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/$name.json" > "$DIR/nav/$name.json"
}
for seed in ${SEEDS:-1 2 3}; do
  for sim in mujoco isaac; do cell $sim unitree_a1 $seed; done
  for sim in gazebo mujoco isaac; do cell $sim unitree_go2 $seed; done
  cell mujoco unitree_b2 $seed
done
echo ALLDONE >> "$DIR/progress-nav.txt"
