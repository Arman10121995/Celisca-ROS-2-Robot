#!/bin/bash
# V10: State Lattice with the near-goal 2D fallback tree, same protocol and seeds as the 2026-11-28 round.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v10-lattice-fallback-20261201
source "$HERE/scripts/ssd_env.sh" >/dev/null; export ROS_DOMAIN_ID=117 GOALS=3 ROBOT_RADIUS=0.12
LOCK="$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock"; DIR=$(cd "$(dirname "$0")" && pwd)
for seed in 11 23 37 41 53; do
  flock -w 3600 "$LOCK" "$HERE/scripts/planner_comparison.sh" "$RUN" gazebo bumperbot nav_maze global_planning state_lattice_planner "$seed" local_planning:=pure_pursuit > /dev/null 2>&1
  echo "state_lattice_planner (near-goal fallback) $seed exit=$?" >> "$DIR/progress.txt"
done
echo ALLDONE >> "$DIR/progress.txt"
