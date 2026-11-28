#!/bin/bash
# V10: the four global planners not yet compared (NavFn, Smac Hybrid-A*, Smac State Lattice, robot_lab Voronoi)
# on the R7.6 protocol of the 11-22 round, with A* and Dijkstra re-run as same-revision references.
# Local controller fixed: local_planning:=pure_pursuit (Nav2 Regulated Pure Pursuit). One trial per lock hold.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v10-more-planners-20261128
source "$HERE/scripts/ssd_env.sh" >/dev/null; export ROS_DOMAIN_ID=117 GOALS=3 ROBOT_RADIUS=0.12
LOCK="$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock"; DIR=$(cd "$(dirname "$0")" && pwd)
trial() { # dir planner seed
  flock -w 3600 "$LOCK" "$HERE/scripts/planner_comparison.sh" "$1" gazebo bumperbot nav_maze global_planning "$2" "$3" local_planning:=pure_pursuit > /dev/null 2>&1
  echo "global_planning $2 $3 exit=$?" >> "$DIR/progress.txt"; }
for seed in 11 23 37 41 53; do
  for p in navfn_planner hybrid_a_star_planner state_lattice_planner voronoi_planner a_star_planner dijkstra_planner; do trial $RUN/global $p $seed; done
done
echo ALLDONE >> "$DIR/progress.txt"
