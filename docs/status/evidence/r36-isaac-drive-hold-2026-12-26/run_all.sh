#!/bin/bash
# PR2 and TIAGo on Isaac with the drive hold (predeclared in README.md). Every run counts.
cd /workspace/molar/ros_ws/bumperbot_ws; export ROS_DOMAIN_ID=117
R=${OUT:-/workspace/molar/robot_lab_runtime/r36-isaac-drive-hold-20261226}; mkdir -p "$R"
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git rev-parse HEAD > "$R/revision.txt"; git status --short >> "$R/revision.txt"
note() { echo "$1 exit=$2 $(date -Is)" | tee -a "$R/progress.txt"; sleep 5; }
colcon build --packages-select robot_lab_isaac > "$R/build.txt" 2>&1 9>&- < /dev/null; code=$?; note build $code; [ $code = 0 ] || exit 1
SPAWNER=install/robot_lab_isaac/lib/python3.10/site-packages/robot_lab_isaac/isaac_spawner.py
grep -q DriveHold $SPAWNER || { note drive_hold_missing 1; exit 1; }
sha256sum $SPAWNER src/robot_lab_utils/robot_lab_utils/urdf_articulation.py >> "$R/revision.txt"
while read -r robot radius drive; do
  CHECK_ARGS="$drive" TIMEOUT=600 timeout 1200 scripts/sim_drive_check.sh isaac $robot nav_empty "$R/${robot}_drive.json" allow_experimental_assets:=true 9>&- < /dev/null
  note ${robot}_drive $?
  timeout --signal=INT --kill-after=60 1800 python3 scripts/run_with_launch.py --log "$R/${robot}_arm.launch.log" \
    --launch "simulator:=isaac robot_model:=$robot mode:=display map_name:=nav_empty gui:=false start_rviz:=false allow_experimental_assets:=true" \
    -- python3 scripts/screen_urdf_arm.py --settle-timeout 60 --progress "$R/${robot}_arm.progress.json" > "$R/${robot}_arm.txt" 2>&1 9>&- < /dev/null
  note ${robot}_arm $?
  for seed in 1 2 3; do
    n=isaac_${robot}_nav_obstacle_seed$seed
    CHECK_ARGS="--base base_footprint --robot-radius $radius --seed $seed" timeout 1200 \
      scripts/sim_nav_mission.sh isaac $robot nav_obstacle "$R/$n.json" allow_experimental_assets:=true 9>&- < /dev/null
    note $n $?
  done
done <<'T'
asset_pr2_drive 0.58 --speed-scale 0.6 --strafe
asset_pal_tiago 0.30 --speed-scale 0.6
T
echo ALLDONE | tee -a "$R/progress.txt"
