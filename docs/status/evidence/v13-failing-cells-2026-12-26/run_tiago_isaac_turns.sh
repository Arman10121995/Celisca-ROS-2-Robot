#!/bin/bash
# The Isaac part of run_tiago_turns.sh again: a fault in the runtime stopped six of its seven settings.
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117
R=/workspace/molar/robot_lab_runtime/v13-failing-cells-20261226/tiago_isaac
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
{ git rev-parse HEAD; sha256sum src/robot_lab_isaac/python/robot_lab_isaac/isaac_runtime.py; } > $R/revision2.txt
timeout 3000 python3 docs/status/evidence/v13-failing-cells-2026-12-26/tiago_isaac_turn.py \
  $R/isaac_cfg.json $R/turns2 9>&- < /dev/null 2>&1 | tee $R/turns2.txt
echo ALLDONE
