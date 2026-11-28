#!/bin/bash
# V10: Hybrid-A* again after the diff-drive turning radius change (0.15 m, DUBIN), same protocol and seeds.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v10-more-planners-20261128/hybrid-diff-radius
source "$HERE/scripts/ssd_env.sh" >/dev/null; export ROS_DOMAIN_ID=117 GOALS=3 ROBOT_RADIUS=0.12
LOCK="$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock"; DIR=$(cd "$(dirname "$0")" && pwd)
for seed in 11 23 37 41 53; do
  flock -w 3600 "$LOCK" "$HERE/scripts/planner_comparison.sh" "$RUN" gazebo bumperbot nav_maze global_planning hybrid_a_star_planner "$seed" local_planning:=pure_pursuit > /dev/null 2>&1
  echo "hybrid_a_star_planner (0.15 m) $seed exit=$?" >> "$DIR/progress-hybrid-diff.txt"
done
echo ALLDONE >> "$DIR/progress-hybrid-diff.txt"
