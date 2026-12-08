#!/bin/bash
# Gazebo hexapod saved-map goal repeated three times (November 20: Nav2 succeeded, truth 0.157 m, one run).
set -u
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null
export ROS_DOMAIN_ID=117 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
for i in 1 2 3; do
  out=/workspace/molar/robot_lab_runtime/r106-gait-isaac-rate-20261208/gazebo-hexapod-$i
  [ -e "$out" ] && continue
  flock /workspace/molar/robot_lab_runtime/physics-qualification.lock \
    python3 scripts/qualify_gait_saved_map.py --output "$out" --simulator gazebo --timeout 600 --robots hexapod_ros2
  echo "gazebo-hexapod-$i exit=$?" >> docs/status/evidence/r106-gait-isaac-rate-2026-12-08/progress.txt
done
