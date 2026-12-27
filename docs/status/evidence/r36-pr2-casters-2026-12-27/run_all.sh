#!/bin/bash
# R3.6 (predeclared in README.md): PR2 with +-270 degree casters and, on Isaac, measured caster angles. Every run counts.
cd /workspace/molar/ros_ws/bumperbot_ws; export ROS_DOMAIN_ID=117
ROBOT=asset_pr2_drive; R=${OUT:-/workspace/molar/robot_lab_runtime/r36-pr2-casters-20261227}; mkdir -p "$R"
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git rev-parse HEAD > "$R/revision.txt"; git status --short >> "$R/revision.txt"
note() { echo "$1 exit=$2 $(date -Is)" | tee -a "$R/progress.txt"; sleep 5; }
python3 scripts/provision_pr2_drive.py > "$R/provision.txt" 2>&1 9>&- < /dev/null; code=$?; note provision $code; [ $code = 0 ] || exit 1
colcon build --packages-select robot_lab_isaac > "$R/build.txt" 2>&1 9>&- < /dev/null; code=$?; note build $code; [ $code = 0 ] || exit 1
SPAWNER=install/robot_lab_isaac/lib/python3.10/site-packages/robot_lab_isaac/isaac_spawner.py
grep -q measured_steer $SPAWNER || { note measured_steer_missing 1; exit 1; }
python3 - <<'P' >> "$R/revision.txt" || { note limit_missing 1; exit 1; }
from robot_lab_utils.installed_assets import installed_profiles
limit = installed_profiles('robots')['asset_pr2_drive']['drive']['max_steer']
print('max_steer', limit)
assert limit > 4.7
P
sha256sum $SPAWNER src/robot_lab_utils/robot_lab_utils/drive_kinematics.py >> "$R/revision.txt"
for simulator in isaac mujoco pybullet; do
  CHECK_ARGS="--speed-scale 0.6 --strafe" TIMEOUT=600 timeout 1200 scripts/sim_drive_check.sh $simulator $ROBOT nav_empty "$R/${simulator}_drive.json" allow_experimental_assets:=true 9>&- < /dev/null
  note ${simulator}_drive $?
  for seed in 1 2 3; do
    CHECK_ARGS="--base base_footprint --robot-radius 0.58 --seed $seed" timeout 1200 \
      scripts/sim_nav_mission.sh $simulator $ROBOT nav_obstacle "$R/${simulator}_nav_obstacle_seed$seed.json" allow_experimental_assets:=true 9>&- < /dev/null
    note ${simulator}_nav_obstacle_seed$seed $?
  done
done
echo ALLDONE | tee -a "$R/progress.txt"
