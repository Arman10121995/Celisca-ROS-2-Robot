#!/bin/bash
# Stretch 3 with its own Nav2 settings (predeclared 2026-12-26): nav_obstacle seeds 1-6 on PyBullet and Isaac,
# then the walled-lab Nav2 fetch, whose routes the larger radius could close. Each run counts, whatever it does.
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117
R=${OUT:-/workspace/molar/robot_lab_runtime/v13-failing-cells-20261226/stretch_nav}
F=$R/../stretch_fetch; mkdir -p $R $F
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
colcon build --packages-select robot_lab_navigation robot_lab_bringup > $R/build.log 2>&1 || { echo build failed; exit 1; }
python3 -m pytest -q src/robot_lab_bringup/test/test_wheel_navigation_contract.py > $R/contract-tests.log 2>&1 || { tail -20 $R/contract-tests.log; exit 1; }
git rev-parse HEAD > $R/revision.txt
sha256sum install/robot_lab_navigation/share/robot_lab_navigation/config/robots/asset_hello_stretch3.yaml >> $R/revision.txt
for seed in 1 2 3 4 5 6; do for sim in pybullet isaac; do
  n=${sim}_asset_hello_stretch3_nav_obstacle_seed$seed
  CHECK_ARGS="--base base_link --robot-radius 0.34 --seed $seed" timeout 1200 \
    scripts/sim_nav_mission.sh $sim asset_hello_stretch3 nav_obstacle $R/$n.json allow_experimental_assets:=true 9>&-
  echo "$n exit=$? $(date -Is)" | tee -a $R/progress.txt
done; done
sha256sum src/robot_lab_bringup/scripts/urdf_pick_place.py > $F/pick-node.sha256
for run in pybullet:1 pybullet:2 isaac:1; do
  n=${run%:*}_walled_nav2_r${run#*:}
  timeout 1500 python3 scripts/run_with_launch.py --log $F/$n.launch.log --launch \
    "robot_model:=asset_hello_stretch3 simulator:=${run%:*} mode:=nav map_name:=mobile_fetch_lab_walled allow_experimental_assets:=true" -- \
    python3 scripts/arm_pick_place_check.py --robot asset_hello_stretch3 --object fetch_block --support drop_table \
    --transit nav2 --ready-timeout 400 --task-timeout 900 > $F/$n.json 2> $F/$n.err 9>&-
  echo "$n exit=$? $(date -Is)" | tee -a $F/progress.txt
done
echo ALLDONE
