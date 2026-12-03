#!/bin/bash
# V4: B2 on MuJoCo (forward_arc) with xy_goal_tolerance 0.15 (was 0.25), the 11-22 legged Nav2 mission
# (nav_obstacle, goals within 0.30 m of truth, heading unchecked), seeds 1-3, the committed backup tree.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v4-b2-goal-tolerance-20261203
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for seed in ${SEEDS:-1 2 3}; do
  out="$RUN/mujoco_unitree_b2_seed${seed}_nav_obstacle.json"
  [ -s "$out" ] || CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $seed" flock -w 3600 "$LOCK" \
    timeout --signal=INT 1800 "$HERE/scripts/sim_nav_mission.sh" mujoco unitree_b2 nav_obstacle "$out" > "$out.run.log" 2>&1
  echo "mujoco unitree_b2 seed$seed exit=$?" >> "$DIR/progress.txt"; sleep 3
done
echo ALLDONE >> "$DIR/progress.txt"
