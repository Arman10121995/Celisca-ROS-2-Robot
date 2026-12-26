#!/bin/bash
# After the PyBullet odometry fix of 2026-12-26 (predeclared): the robots whose centre of mass is off base_link.
# Stretch 3 nav_obstacle seeds 1-6, every run counts; TurtleBot 4 seed 1, a failure is repeated with seeds 2 and 3.
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117
R=${OUT:-/workspace/molar/robot_lab_runtime/v13-failing-cells-20261226/odometry_nav}; mkdir -p $R
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
colcon build --packages-select robot_lab_pybullet > $R/build.log 2>&1 || { echo build failed; exit 1; }
python3 -m pytest -q src/robot_lab_pybullet/test > $R/tests.log 2>&1 || { tail -20 $R/tests.log; exit 1; }
git rev-parse HEAD > $R/revision.txt
sha256sum install/robot_lab_pybullet/lib/python3.10/site-packages/robot_lab_pybullet/pybullet_spawner.py >> $R/revision.txt
while read robot radius seeds; do for seed in $seeds; do
  n=pybullet_${robot}_nav_obstacle_seed$seed
  CHECK_ARGS="--base base_link --robot-radius $radius --seed $seed" timeout 1200 \
    scripts/sim_nav_mission.sh pybullet $robot nav_obstacle $R/$n.json allow_experimental_assets:=true 9>&- < /dev/null
  code=$?; echo "$n exit=$code $(date -Is)" | tee -a $R/progress.txt
  [ $code = 0 ] && [ $seed = 1 ] && [ "$seeds" = "1 2 3" ] && break
done; done <<'T'
asset_hello_stretch3 0.34 1 2 3 4 5 6
asset_turtlebot4_standard 0.185 1 2 3
asset_turtlebot4_lite 0.185 1 2 3
T
echo ALLDONE
