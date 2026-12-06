#!/bin/bash
# V10: MPPI alone (arrival_controller:=false) on the R7.7 local-planner protocol (Gazebo nav_maze, A* global,
# seeds 11 23 37 41 53, three goals each, 0.07 m / 0.03 rad goal window), stock and inside the goal-latching
# wrapper (mppi_goal_latch:=true).
#   VARIANTS "latch stock"   SEEDS "11 23 37 41 53"
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v10-mppi-latch-20261206
source "$HERE/scripts/ssd_env.sh" >/dev/null; export ROS_DOMAIN_ID=117 GOALS=3 ROBOT_RADIUS=0.12
LOCK="$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock"; DIR=$(cd "$(dirname "$0")" && pwd)
for variant in ${VARIANTS:-latch stock}; do
  latch=false; [ "$variant" = latch ] && latch=true
  for seed in ${SEEDS:-11 23 37 41 53}; do
    flock -w 3600 "$LOCK" "$HERE/scripts/planner_comparison.sh" "$RUN/$variant" gazebo bumperbot nav_maze local_planning \
      mppi_controller "$seed" global_planning:=a_star_planner arrival_controller:=false mppi_goal_latch:=$latch > /dev/null 2>&1
    echo "$variant seed$seed exit=$?" >> "$DIR/progress.txt"
  done
done
echo ALLDONE >> "$DIR/progress.txt"
