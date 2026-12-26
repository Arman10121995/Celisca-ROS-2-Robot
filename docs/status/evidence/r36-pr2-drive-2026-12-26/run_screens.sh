#!/bin/bash
# R3.6 (predeclared): the PR2 on its driven casters. Hand-stepped probe on MuJoCo and PyBullet, then per simulator an arm
# screen, a drive check and nav_obstacle missions with seeds 1-3. All runs count.
# Usage: run_screens.sh [simulator ...]   (default: mujoco pybullet isaac)
cd /workspace/molar/ros_ws/bumperbot_ws; HERE=docs/status/evidence/r36-pr2-drive-2026-12-26
ROBOT=asset_pr2_drive; export ROS_DOMAIN_ID=117
R=${OUT:-/workspace/molar/robot_lab_runtime/r36-pr2-drive-20261226}; mkdir -p "$R"
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git rev-parse HEAD > "$R/revision.txt"; git status --short >> "$R/revision.txt"
note() { echo "$1 exit=$2 $(date -Is)" | tee -a "$R/progress.txt"; sleep 5; }
declare -A WORLD=([mujoco]=src/robot_lab_maps/mjcf/nav_empty.xml
  [pybullet]=install/robot_lab_maps/share/robot_lab_maps/maps/nav_empty/worlds/nav_empty.world)
SIMS=${*:-mujoco pybullet isaac}
# 9>&-: a leftover process must not keep the lock.
for s in $SIMS; do
  [ -n "${WORLD[$s]}" ] || continue
  OMP_NUM_THREADS=1 timeout 1800 python3 $HERE/pr2_probe.py $s $ROBOT "${WORLD[$s]}" > "$R/${s}_probe.txt" 2>&1 9>&- < /dev/null
  note ${s}_probe $?
done
for s in $SIMS; do
  timeout --signal=INT --kill-after=60 1800 python3 scripts/run_with_launch.py --log "$R/${s}_arm.launch.log" \
    --launch "simulator:=$s robot_model:=$ROBOT mode:=display map_name:=nav_empty gui:=false start_rviz:=false allow_experimental_assets:=true" \
    -- python3 scripts/screen_urdf_arm.py --settle-timeout 60 > "$R/${s}_arm.txt" 2>&1 9>&- < /dev/null
  note ${s}_arm $?
  CHECK_ARGS="--speed-scale 0.6 --strafe" TIMEOUT=600 timeout 1200 scripts/sim_drive_check.sh $s $ROBOT nav_empty "$R/${s}_drive.json" allow_experimental_assets:=true 9>&- < /dev/null
  note ${s}_drive $?
  for seed in 1 2 3; do
    CHECK_ARGS="--base base_footprint --robot-radius 0.58 --seed $seed" timeout 1200 \
      scripts/sim_nav_mission.sh $s $ROBOT nav_obstacle "$R/${s}_nav_obstacle_seed$seed.json" allow_experimental_assets:=true 9>&- < /dev/null
    note ${s}_nav_obstacle_seed$seed $?
  done
done
echo ALLDONE | tee -a "$R/progress.txt"
