#!/bin/bash
# R3.6 (predeclared): PR2 repeat after two fixes. The roll joints get a softer rate servo and rotor inertia, and the
# navigation overlay is installed. MuJoCo in full, all PyBullet missions, and the Isaac arm screen. All runs count.
cd /workspace/molar/ros_ws/bumperbot_ws; HERE=docs/status/evidence/r36-pr2-drive-2026-12-26
ROBOT=asset_pr2_drive; export ROS_DOMAIN_ID=117
R=${OUT:-/workspace/molar/robot_lab_runtime/r36-pr2-drive-20261226-r2}; mkdir -p "$R"
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git rev-parse HEAD > "$R/revision.txt"; git status --short >> "$R/revision.txt"
note() { echo "$1 exit=$2 $(date -Is)" | tee -a "$R/progress.txt"; sleep 5; }
python3 scripts/provision_pr2_drive.py > "$R/provision.txt" 2>&1 9>&- < /dev/null; code=$?; note provision $code; [ $code = 0 ] || exit 1
colcon build --symlink-install --packages-select robot_lab_navigation > "$R/build.txt" 2>&1 9>&- < /dev/null; code=$?; note build $code; [ $code = 0 ] || exit 1
[ -e install/robot_lab_navigation/share/robot_lab_navigation/config/robots/$ROBOT.yaml ] || { note overlay_missing 1; exit 1; }
arm() {
  timeout --signal=INT --kill-after=60 1800 python3 scripts/run_with_launch.py --log "$R/${1}_arm.launch.log" \
    --launch "simulator:=$1 robot_model:=$ROBOT mode:=display map_name:=nav_empty gui:=false start_rviz:=false allow_experimental_assets:=true" \
    -- python3 scripts/screen_urdf_arm.py --settle-timeout 60 --progress "$R/${1}_arm.progress.json" > "$R/${1}_arm.txt" 2>&1 9>&- < /dev/null
  note ${1}_arm $?
}
nav() {
  for seed in 1 2 3; do
    CHECK_ARGS="--base base_footprint --robot-radius 0.58 --seed $seed" timeout 1200 \
      scripts/sim_nav_mission.sh $1 $ROBOT nav_obstacle "$R/${1}_nav_obstacle_seed$seed.json" allow_experimental_assets:=true 9>&- < /dev/null
    note ${1}_nav_obstacle_seed$seed $?
  done
}
OMP_NUM_THREADS=1 timeout 1800 python3 $HERE/pr2_probe.py mujoco $ROBOT src/robot_lab_maps/mjcf/nav_empty.xml > "$R/mujoco_probe.txt" 2>&1 9>&- < /dev/null
note mujoco_probe $?
arm mujoco
CHECK_ARGS="--speed-scale 0.6 --strafe" TIMEOUT=600 timeout 1200 scripts/sim_drive_check.sh mujoco $ROBOT nav_empty "$R/mujoco_drive.json" allow_experimental_assets:=true 9>&- < /dev/null
note mujoco_drive $?
nav mujoco; nav pybullet; arm isaac
echo ALLDONE | tee -a "$R/progress.txt"
