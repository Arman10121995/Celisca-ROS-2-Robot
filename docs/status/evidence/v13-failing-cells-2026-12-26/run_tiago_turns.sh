#!/bin/bash
# TIAGo turns too slowly on MuJoCo and Isaac (predeclared). Isaac: diagnosis only (tiago_isaac_turn.py).
# MuJoCo: nav_obstacle seeds 1-3 again with wheel gain 100 instead of 10; all three count.
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117
R=/workspace/molar/robot_lab_runtime/v13-failing-cells-20261226; N=$R/tiago_gain_nav; mkdir -p $N
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git rev-parse HEAD > $N/revision.txt
sha256sum install/robot_lab_robots/share/robot_lab_robots/config/installed_overlays.yaml >> $N/revision.txt
for seed in 1 2 3; do
  n=mujoco_asset_pal_tiago_nav_obstacle_seed$seed
  CHECK_ARGS="--base base_footprint --robot-radius 0.30 --seed $seed" timeout 1200 \
    scripts/sim_nav_mission.sh mujoco asset_pal_tiago nav_obstacle $N/$n.json allow_experimental_assets:=true 9>&- < /dev/null
  code=$?; echo "$n exit=$code $(date -Is)" | tee -a $N/progress.txt
done
timeout 3000 python3 docs/status/evidence/v13-failing-cells-2026-12-26/tiago_isaac_turn.py \
  $R/tiago_isaac/isaac_cfg.json $R/tiago_isaac/turns 9>&- < /dev/null 2>&1 | tee $R/tiago_isaac/turns.txt
echo ALLDONE
