#!/bin/bash
# Second CELISCA vacuum round, after the back-off and stall-check fixes (predeclared; all runs count).
# Oomwoo, Gazebo, Room 4 + Room 5, 3 runs. Records the scans, TF, poses and contacts of each run.
set -m   # the recorder gets its own process group and keeps SIGINT
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117
R=${OUT:-/workspace/molar/robot_lab_runtime/v13-failing-cells-20261226/vacuum_backoff}
mkdir -p $R
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git rev-parse HEAD > $R/revision.txt
nice colcon build --packages-select robot_lab_vacuum_cleaning > $R/build.log 2>&1 9>&- || { echo BUILDFAILED; exit 1; }
sha256sum src/robot_lab_vacuum_cleaning/robot_lab_vacuum_cleaning/{mission,vacuum_cleaner}.py >> $R/revision.txt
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
