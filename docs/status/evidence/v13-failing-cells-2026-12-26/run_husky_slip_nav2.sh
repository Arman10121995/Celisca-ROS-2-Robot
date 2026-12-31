#!/bin/bash
# V13: the six Husky missions of run_husky_slip_nav.sh again, now with the slip in the spawned model.
# In the first round the launch file left it out of navigation launches; husky_slip_navigation.patch corrects that.
# Seeds and rule are unchanged. The spawned model of the first mission is checked for the slip before the round counts.
cd /workspace/molar/ros_ws/bumperbot_ws; HERE=docs/status/evidence/v13-failing-cells-2026-12-26
export ROS_DOMAIN_ID=117
R=/workspace/molar/robot_lab_runtime/v13-failing-cells-20261226/husky_slip_nav2; mkdir -p "$R"
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
grep -q gazebo_wheel_slip src/robot_lab_robots/config/installed_overlays.yaml || git apply $HERE/husky_slip.patch || exit 1
grep -q "Navigation runs without the display plugins" src/robot_lab_description/launch/gazebo.launch.py \
  || git apply $HERE/husky_slip_navigation.patch || exit 1
{ git rev-parse HEAD; git status --short; sha256sum $HERE/husky_slip.patch $HERE/husky_slip_navigation.patch; } > "$R/revision.txt"
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -p no:cacheprovider \
  src/robot_lab_bringup/test/test_world_copy_paths.py > "$R/tests.txt" 2>&1 9>&- < /dev/null || { echo "TESTS FAILED" | tee -a "$R/progress.txt"; exit 1; }
for seed in 1 2 3 4 5 6; do
  if [ $seed = 1 ]; then   # the model as published while the first mission runs
    ( sleep 45; timeout 40 ros2 topic echo --once --full-length --field data --qos-durability transient_local \
        --qos-reliability reliable /robot_description std_msgs/msg/String > "$R/spawned.txt" 2>&1 ) 9>&- < /dev/null &
  fi
  CHECK_ARGS="--base base_link --robot-radius 0.62 --seed $seed" timeout 1200 scripts/sim_nav_mission.sh \
    gazebo asset_husky nav_obstacle "$R/gazebo_asset_husky_nav_obstacle_seed$seed.json" allow_experimental_assets:=true 9>&- < /dev/null
  echo "gazebo_asset_husky_nav_obstacle_seed$seed exit=$? $(date -Is)" | tee -a "$R/progress.txt"; sleep 5
done
echo "wheels with slip in the spawned model $(grep -o '<slip2>' "$R/spawned.txt" | wc -l)" | tee -a "$R/progress.txt"
echo ALLDONE | tee -a "$R/progress.txt"
