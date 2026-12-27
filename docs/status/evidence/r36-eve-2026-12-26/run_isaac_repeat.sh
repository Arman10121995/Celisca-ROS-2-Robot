#!/bin/bash
# R3.6: EVE R3 on Isaac after the frictionless base material was kept off the drive wheels (2026-12-27).
# Holds still for 10 s, then the arm screen, the drive check and three missions of run_screens.sh, same criteria.
cd /workspace/molar/ros_ws/bumperbot_ws; HERE=docs/status/evidence/r36-eve-2026-12-26
ROBOT=asset_halodi_eve_r3_drive; export ROS_DOMAIN_ID=117
CFG=/workspace/molar/robot_lab_runtime/r36-eve-20261226-r2/isaac_cfg.json
R=/workspace/molar/robot_lab_runtime/r36-eve-20261227-isaac; mkdir -p "$R"
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git rev-parse HEAD > "$R/revision.txt"; git status --short >> "$R/revision.txt"
note() { echo "$1 exit=$2 $(date -Is)" | tee -a "$R/progress.txt"; sleep 5; }
colcon build --packages-select robot_lab_isaac > "$R/build.log" 2>&1 9>&- < /dev/null
code=$?; note build $code; [ $code = 0 ] || exit 1
timeout 900 python3 $HERE/isaac_stability.py "$CFG" "$R/isaac_stability" --only baseline > "$R/isaac_stability.txt" 2>&1 9>&- < /dev/null
note isaac_stability $?
timeout --signal=INT --kill-after=60 3000 python3 scripts/run_with_launch.py --timeout 2700 --log "$R/isaac_arm.launch.log" \
  --launch "simulator:=isaac robot_model:=$ROBOT mode:=display map_name:=nav_empty gui:=false start_rviz:=false allow_experimental_assets:=true" \
  -- python3 scripts/screen_urdf_arm.py --settle-timeout 60 --progress "$R/isaac_arm.progress.jsonl" > "$R/isaac_arm.txt" 2>&1 9>&- < /dev/null
note isaac_arm $?
CHECK_ARGS="--speed-scale 0.4" TIMEOUT=600 timeout 1200 scripts/sim_drive_check.sh isaac $ROBOT nav_empty "$R/isaac_drive.json" allow_experimental_assets:=true 9>&- < /dev/null
note isaac_drive $?
for seed in 1 2 3; do
  CHECK_ARGS="--base base_footprint --robot-radius 0.58 --seed $seed" timeout 1200 \
    scripts/sim_nav_mission.sh isaac $ROBOT nav_obstacle "$R/isaac_nav_obstacle_seed$seed.json" allow_experimental_assets:=true 9>&- < /dev/null
  note isaac_nav_obstacle_seed$seed $?
done
echo ALLDONE | tee -a "$R/progress.txt"
