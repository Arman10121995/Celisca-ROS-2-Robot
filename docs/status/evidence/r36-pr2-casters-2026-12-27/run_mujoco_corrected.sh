#!/bin/bash
# The MuJoCo part of run_all.sh with the corrected profile: the driven PR2 no longer inherits the welded base's
# contact exclusions, which stopped it from spawning on December 28 and 31.
cd /workspace/molar/ros_ws/bumperbot_ws; export ROS_DOMAIN_ID=117
ROBOT=asset_pr2_drive; R=/workspace/molar/robot_lab_runtime/r36-pr2-casters-20261227/mujoco-corrected; mkdir -p "$R"
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
{ git rev-parse HEAD; git status --short; } > "$R/revision.txt"
note() { echo "$1 exit=$2 $(date -Is)" | tee -a "$R/progress.txt"; sleep 5; }
python3 scripts/provision_pr2_drive.py > "$R/provision.txt" 2>&1 9>&- < /dev/null; code=$?; note provision $code; [ $code = 0 ] || exit 1
colcon build --packages-select robot_lab_mujoco > "$R/build.txt" 2>&1 9>&- < /dev/null; code=$?; note build $code; [ $code = 0 ] || exit 1
python3 - <<'P' >> "$R/revision.txt" || { note exclusions_still_present 1; exit 1; }
from robot_lab_utils.installed_assets import installed_profiles
assert 'mujoco_base_contact_exclusions' not in installed_profiles('robots')['asset_pr2_drive']['articulation']
P
sha256sum install/robot_lab_mujoco/lib/python3.10/site-packages/robot_lab_mujoco/mujoco_spawner.py >> "$R/revision.txt"
CHECK_ARGS="--speed-scale 0.6 --strafe" TIMEOUT=300 timeout 600 scripts/sim_drive_check.sh mujoco $ROBOT nav_empty "$R/mujoco_drive.json" allow_experimental_assets:=true 9>&- < /dev/null
code=$?; note mujoco_drive $code; [ $code = 0 ] || exit 1
for seed in 1 2 3; do
  CHECK_ARGS="--base base_footprint --robot-radius 0.58 --seed $seed" timeout 1200 \
    scripts/sim_nav_mission.sh mujoco $ROBOT nav_obstacle "$R/mujoco_nav_obstacle_seed$seed.json" allow_experimental_assets:=true 9>&- < /dev/null
  note mujoco_nav_obstacle_seed$seed $?
done
echo ALLDONE | tee -a "$R/progress.txt"
