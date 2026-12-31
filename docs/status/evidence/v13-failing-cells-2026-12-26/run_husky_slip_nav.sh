#!/bin/bash
# V13: Husky on Gazebo with a sideways wheel slip of 0.001, the value chosen in run_husky_slip.sh.
# Six nav_obstacle missions, seeds 1 to 6, as in the round that passed 0 of 6 (2026-12-31).
cd /workspace/molar/ros_ws/bumperbot_ws; HERE=docs/status/evidence/v13-failing-cells-2026-12-26
export ROS_DOMAIN_ID=117
R=/workspace/molar/robot_lab_runtime/v13-failing-cells-20261226/husky_slip_nav; mkdir -p "$R"
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
grep -q gazebo_wheel_slip src/robot_lab_robots/config/installed_overlays.yaml || git apply $HERE/husky_slip.patch || exit 1
{ git rev-parse HEAD; git status --short; sha256sum $HERE/husky_slip.patch; } > "$R/revision.txt"
for seed in 1 2 3 4 5 6; do
  CHECK_ARGS="--base base_link --robot-radius 0.62 --seed $seed" timeout 1200 scripts/sim_nav_mission.sh \
    gazebo asset_husky nav_obstacle "$R/gazebo_asset_husky_nav_obstacle_seed$seed.json" allow_experimental_assets:=true 9>&- < /dev/null
  echo "gazebo_asset_husky_nav_obstacle_seed$seed exit=$? $(date -Is)" | tee -a "$R/progress.txt"; sleep 5
done
echo ALLDONE | tee -a "$R/progress.txt"
