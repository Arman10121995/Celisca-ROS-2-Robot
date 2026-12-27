#!/bin/bash
# Third CELISCA vacuum round, with walls that hold from both sides on Gazebo (predeclared; all runs count).
# First a push against the wall the robot slipped into, with the old one-sided
# faces and with the new ones; then the same three room jobs as before.
set -m   # the recorder gets its own process group and keeps SIGINT
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117
E=$PWD/docs/status/evidence/v13-failing-cells-2026-12-26
R=${OUT:-/workspace/molar/robot_lab_runtime/v13-failing-cells-20261226/vacuum_walls}
mkdir -p $R
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
{ git rev-parse HEAD
  sha256sum src/robot_lab_utils/robot_lab_utils/gazebo_physics_world.py src/robot_lab_bringup/config/sim_maps.yaml \
    src/robot_lab_vacuum_cleaning/robot_lab_vacuum_cleaning/{mission,vacuum_cleaner}.py; } > $R/revision.txt
sed '/two_sided_collisions: true/d' src/robot_lab_bringup/config/sim_maps.yaml > $R/sim_maps_one_sided.yaml
for faces in one_sided two_sided; do
  maps=$PWD/src/robot_lab_bringup/config/sim_maps.yaml
  [ $faces = one_sided ] && maps=$R/sim_maps_one_sided.yaml
  MODE=slam CHECKER=$E/wall_push_check.py timeout --signal=INT --kill-after=60 900 \
    scripts/sim_drive_check.sh gazebo oomwoo celisca_floor_1_furniture $R/push_$faces.json sim_maps_config:=$maps \
    spawn_x:=-6.26 spawn_y:=5.3 spawn_yaw:=1.5708 9>&- < /dev/null
  echo "push_$faces exit=$? $(date -Is)" | tee -a $R/progress.txt
  sleep 5
done
START='{"cmd":"start","edge":true,"mode":"rooms","room_points":[[1.721,1.629],[-6.11,3.384]]}'
for run in 1 2 3; do
  n=gazebo_celisca_rooms_run$run
  rm -rf $R/$n.bag
  ros2 bag record -o $R/$n.bag /scan /tf /tf_static /amcl_pose /odom /odom/ground_truth /cmd_vel /bumper \
    > $R/$n.bag.log 2>&1 9>&- < /dev/null &
  bag=$!
  timeout --signal=INT 3900 scripts/sim_vacuum_mission.sh gazebo oomwoo celisca_floor_1_furniture $R/$n.json "$START" 9>&- < /dev/null
  code=$?
  kill -INT -- -$bag 2>/dev/null; wait $bag 2>/dev/null
  echo "$n exit=$code $(date -Is)" | tee -a $R/progress.txt
done
echo ALLDONE
