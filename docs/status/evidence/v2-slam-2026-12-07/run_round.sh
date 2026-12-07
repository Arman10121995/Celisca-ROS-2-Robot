#!/bin/bash
# V2: Bumperbot SLAM (mode:=slam, slam_toolbox) on Gazebo, MuJoCo, PyBullet and Isaac on nav_obstacle (default loop)
# and nav_maze (A* route via (8, 8) and (-8, 8) and back), scored by scripts/slam_mapping_check.sh against truth and
# the reference map; then 3D SLAM (mode:=3d_slam, RTAB-Map) on MuJoCo and Gazebo on nav_obstacle (the trailing
# mode:=3d_slam overrides the checker's mode:=slam; ros2 launch keeps the last value).
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v2-slam-20261207
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
cell() { # name sim map [launch args...]
  local name=$1 sim=$2 map=$3; shift 3
  flock -w 7200 "$LOCK" timeout --signal=INT 1500 bash "$HERE/scripts/slam_mapping_check.sh" "$sim" bumperbot "$map" "$RUN/$name.json" "$@" \
    > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress.txt"
}
for sim in ${SIMS:-gazebo mujoco pybullet isaac}; do
  [ -n "${MAZE_ONLY:-}" ] || cell slam-$sim-nav_obstacle $sim nav_obstacle
  CHECK_ARGS="--waypoints 8.0,8.0;-8.0,8.0" cell slam-$sim-nav_maze $sim nav_maze
done
for sim in ${SIMS3D-mujoco gazebo}; do
  cell slam3d-$sim-nav_obstacle $sim nav_obstacle mode:=3d_slam
done
echo ALLDONE >> "$DIR/progress.txt"
