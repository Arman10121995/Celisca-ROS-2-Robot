#!/bin/bash
# Differential robots whose own DWB limits did not reach the controller before 2026-12-26 (predeclared):
# one nav_obstacle mission per robot and simulator, seed 1. A failure is repeated with seeds 2 and 3; every run counts.
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117
R=${OUT:-/workspace/molar/robot_lab_runtime/v13-failing-cells-20261226/limits_nav}; mkdir -p $R
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
colcon build --packages-select robot_lab_navigation robot_lab_bringup > $R/build.log 2>&1 || { echo build failed; exit 1; }
git rev-parse HEAD > $R/revision.txt
sha256sum install/robot_lab_navigation/share/robot_lab_navigation/launch/navigation.launch.py >> $R/revision.txt
while read robot base radius sims; do for sim in $sims; do for seed in 1 2 3; do
  n=${sim}_${robot}_nav_obstacle_seed$seed
  CHECK_ARGS="--base $base --robot-radius $radius --seed $seed" timeout 1200 \
    scripts/sim_nav_mission.sh $sim $robot nav_obstacle $R/$n.json allow_experimental_assets:=true 9>&- < /dev/null
  code=$?; echo "$n exit=$code $(date -Is)" | tee -a $R/progress.txt
  [ $code = 0 ] && [ $seed = 1 ] && break
done; done; done <<'T'
asset_turtlebot3_burger base_footprint 0.185 gazebo mujoco pybullet isaac
asset_turtlebot3_waffle base_footprint 0.26 gazebo mujoco pybullet isaac
asset_turtlebot3_waffle_pi base_footprint 0.26 gazebo mujoco pybullet isaac
asset_turtlebot4_standard base_link 0.185 gazebo mujoco pybullet isaac
asset_turtlebot4_lite base_link 0.185 gazebo mujoco pybullet isaac
asset_husky base_link 0.62 gazebo mujoco pybullet isaac
asset_pal_tiago base_footprint 0.30 mujoco pybullet isaac
molar_hri base_link 0.49 gazebo mujoco pybullet isaac
probot_l base_link 0.49 gazebo mujoco pybullet isaac
T
echo ALLDONE
