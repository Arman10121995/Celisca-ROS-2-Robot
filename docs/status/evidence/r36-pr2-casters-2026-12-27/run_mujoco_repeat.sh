#!/bin/bash
# The MuJoCo part of run_all.sh again: on December 28 the robot never spawned, so nothing was measured.
cd /workspace/molar/ros_ws/bumperbot_ws; export ROS_DOMAIN_ID=117
ROBOT=asset_pr2_drive; R=/workspace/molar/robot_lab_runtime/r36-pr2-casters-20261227/mujoco-repeat; mkdir -p "$R"
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
{ git rev-parse HEAD; git status --short; sha256sum install/robot_lab_mujoco/lib/python3.10/site-packages/robot_lab_mujoco/mujoco_spawner.py src/robot_lab_utils/robot_lab_utils/drive_kinematics.py; } > "$R/revision.txt"
note() { echo "$1 exit=$2 $(date -Is)" | tee -a "$R/progress.txt"; sleep 5; }
CHECK_ARGS="--speed-scale 0.6 --strafe" TIMEOUT=300 timeout 600 scripts/sim_drive_check.sh mujoco $ROBOT nav_empty "$R/mujoco_drive.json" allow_experimental_assets:=true 9>&- < /dev/null
code=$?; note mujoco_drive $code; [ $code = 0 ] || exit 1
for seed in 1 2 3; do
  CHECK_ARGS="--base base_footprint --robot-radius 0.58 --seed $seed" timeout 1200 \
    scripts/sim_nav_mission.sh mujoco $ROBOT nav_obstacle "$R/mujoco_nav_obstacle_seed$seed.json" allow_experimental_assets:=true 9>&- < /dev/null
  note mujoco_nav_obstacle_seed$seed $?
done
echo ALLDONE | tee -a "$R/progress.txt"
