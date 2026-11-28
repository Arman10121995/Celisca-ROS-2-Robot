#!/bin/bash
# V4: the three MuJoCo B2 cells again after B2's xy_goal_tolerance 0.25 -> 0.15, same arguments.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v4-tight-goal-heading-20261128/b2-tolerance-015
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for s in 1 2 3; do
  out="$RUN/mujoco_unitree_b2_seed$s.json"
  CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $s" flock -w 3600 "$LOCK" timeout --signal=INT 1800 "$HERE/scripts/sim_nav_mission.sh" mujoco unitree_b2 nav_obstacle "$out" > "$out.run.log" 2>&1
  echo "b2 seed$s exit=$?" >> "$DIR/progress-b2-tolerance.txt"; sleep 3
done
echo ALLDONE >> "$DIR/progress-b2-tolerance.txt"
