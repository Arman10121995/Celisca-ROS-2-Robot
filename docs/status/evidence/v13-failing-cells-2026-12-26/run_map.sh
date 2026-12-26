#!/bin/bash
# nav_obstacle with the corrected occupancy map (predeclared): seed 1 for every robot and simulator below, and
# seeds 2-6 for the TurtleBot3 Waffle on Gazebo, whose limits_nav run missed the matrix limit. All runs count.
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117
R=${OUT:-/workspace/molar/robot_lab_runtime/v13-failing-cells-20261226/map_nav}; mkdir -p $R
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git rev-parse HEAD > $R/revision.txt
sha256sum install/robot_lab_maps/share/robot_lab_maps/maps/nav_obstacle/maps/map.pgm >> $R/revision.txt
while read robot base radius seeds sims; do for sim in $sims; do for seed in ${seeds//,/ }; do
  n=${sim}_${robot}_nav_obstacle_seed$seed
  CHECK_ARGS="--base $base --robot-radius $radius --seed $seed" timeout 1200 \
    scripts/sim_nav_mission.sh $sim $robot nav_obstacle $R/$n.json allow_experimental_assets:=true 9>&- < /dev/null
  code=$?; echo "$n exit=$code $(date -Is)" | tee -a $R/progress.txt
done; done; done <<'L'
asset_turtlebot3_waffle base_footprint 0.26 1,2,3,4,5,6 gazebo
asset_turtlebot3_waffle base_footprint 0.26 1 mujoco pybullet isaac
asset_turtlebot3_burger base_footprint 0.185 1 gazebo mujoco pybullet isaac
asset_turtlebot3_waffle_pi base_footprint 0.26 1 gazebo mujoco pybullet isaac
asset_turtlebot4_standard base_link 0.185 1 gazebo mujoco pybullet isaac
asset_turtlebot4_lite base_link 0.185 1 gazebo mujoco pybullet isaac
molar_hri base_link 0.49 1 gazebo mujoco pybullet isaac
probot_l base_link 0.49 1 gazebo mujoco pybullet isaac
L
echo ALLDONE
