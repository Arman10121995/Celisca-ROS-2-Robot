#!/bin/bash
# Nav2 missions (detour, cancel, resume, near-obstacle goal) on nav_obstacle, seeds 1-3, final Stretch 3 model.
cd /workspace/molar/ros_ws/bumperbot_ws
export ROS_DOMAIN_ID=117
R=/workspace/molar/robot_lab_runtime/stretch-grasp-20261219/nav
L=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for sim in pybullet isaac; do
  for seed in 1 2 3; do
    CHECK_ARGS="--base base_link --robot-radius 0.34 --seed $seed" flock -w 3600 $L timeout 1200 \
      scripts/sim_nav_mission.sh $sim asset_hello_stretch3 nav_obstacle $R/$sim-seed$seed.json allow_experimental_assets:=true
    echo "exit $?" > $R/$sim-seed$seed.exit
  done
done
echo done > $R/finished
