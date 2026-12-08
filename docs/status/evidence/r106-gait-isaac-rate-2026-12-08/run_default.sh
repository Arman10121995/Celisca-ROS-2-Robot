#!/bin/bash
# Second Isaac round with the new default (no physics_rate argument: 250 Hz), all three multi-leg robots.
set -u
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null
export ROS_DOMAIN_ID=117 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
out=/workspace/molar/robot_lab_runtime/r106-gait-isaac-rate-20261208/default-2
flock /workspace/molar/robot_lab_runtime/physics-qualification.lock \
  python3 scripts/qualify_gait_saved_map.py --output "$out" --simulator isaac --timeout 920 \
  --robots hexapod_ros2 lab_octopod lab_centipede
echo "default-2 exit=$?" >> docs/status/evidence/r106-gait-isaac-rate-2026-12-08/progress.txt
