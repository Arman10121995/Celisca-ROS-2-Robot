#!/bin/bash
# R3.6: after the first EVE R3 round. Builds the bridges with the windowed base-motion interlock, holds EVE still in
# Isaac under nine runtime settings (diagnosis, no pass or fail), then repeats the MuJoCo and PyBullet arm screens.
cd /workspace/molar/ros_ws/bumperbot_ws; HERE=docs/status/evidence/r36-eve-2026-12-26
ROBOT=asset_halodi_eve_r3_drive; export ROS_DOMAIN_ID=117
R=/workspace/molar/robot_lab_runtime/r36-eve-20261226-r2; mkdir -p "$R"
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git rev-parse HEAD > "$R/revision.txt"; git status --short >> "$R/revision.txt"
note() { echo "$1 exit=$2 $(date -Is)" | tee -a "$R/progress.txt"; sleep 5; }
colcon build --packages-select robot_lab_mujoco robot_lab_pybullet robot_lab_isaac > "$R/build.log" 2>&1 9>&- < /dev/null
code=$?; note build $code; [ $code = 0 ] || exit 1
timeout 3000 python3 $HERE/isaac_stability.py "$R/isaac_cfg.json" "$R/isaac_stability" > "$R/isaac_stability.txt" 2>&1 9>&- < /dev/null
note isaac_stability $?
for s in mujoco pybullet; do
  timeout --signal=INT --kill-after=60 1800 python3 scripts/run_with_launch.py --log "$R/${s}_arm.launch.log" \
    --launch "simulator:=$s robot_model:=$ROBOT mode:=display map_name:=nav_empty gui:=false start_rviz:=false allow_experimental_assets:=true" \
    -- python3 scripts/screen_urdf_arm.py --settle-timeout 60 > "$R/${s}_arm.txt" 2>&1 9>&- < /dev/null
  note ${s}_arm $?
done
echo ALLDONE | tee -a "$R/progress.txt"
