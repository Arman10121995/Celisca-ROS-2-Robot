#!/bin/bash
# Repeat of the Husky and TIAGo cells that failed in limits_nav (predeclared): seeds 1-3 on every simulator, all counted.
# Changes under test: AMCL's omnidirectional model for skid steering; TIAGo spawns tucked, turns at its own rate in
# Nav2's Spin recovery, and the MuJoCo lidar no longer waits for rays that pass through the robot's own body.
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117
R=${OUT:-/workspace/molar/robot_lab_runtime/v13-failing-cells-20261226/skid_tiago_nav}; mkdir -p $R
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git rev-parse HEAD > $R/revision.txt
sha256sum install/robot_lab_bringup/share/robot_lab_bringup/launch/simulated_robot.launch.py \
  install/robot_lab_robots/share/robot_lab_robots/config/installed_overlays.yaml \
  install/robot_lab_navigation/share/robot_lab_navigation/config/robots/asset_pal_tiago.yaml \
  install/robot_lab_mujoco/lib/python3.10/site-packages/robot_lab_mujoco/mujoco_spawner.py >> $R/revision.txt
while read robot base radius sims; do for sim in $sims; do for seed in 1 2 3; do
  n=${sim}_${robot}_nav_obstacle_seed$seed
  CHECK_ARGS="--base $base --robot-radius $radius --seed $seed" timeout 1200 \
    scripts/sim_nav_mission.sh $sim $robot nav_obstacle $R/$n.json allow_experimental_assets:=true 9>&- < /dev/null
  code=$?; echo "$n exit=$code $(date -Is)" | tee -a $R/progress.txt
done; done; done <<'T'
asset_husky base_link 0.62 gazebo mujoco pybullet isaac
asset_pal_tiago base_footprint 0.30 mujoco pybullet isaac
T
echo ALLDONE
