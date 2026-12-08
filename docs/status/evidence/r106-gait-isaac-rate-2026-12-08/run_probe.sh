#!/bin/bash
# Octopod saved-map goal on Isaac at a lower physics rate (implicit leg PD drives).
# Usage: run_probe.sh <rate> <tag> [robots...]
set -u
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null
export ROS_DOMAIN_ID=117 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
rate=$1; tag=$2; shift 2
robots=${*:-lab_octopod}
out=/workspace/molar/robot_lab_runtime/r106-gait-isaac-rate-20261208/$tag
mkdir -p "$(dirname "$out")"
flock /workspace/molar/robot_lab_runtime/physics-qualification.lock \
  python3 scripts/qualify_gait_saved_map.py --output "$out" --simulator isaac --timeout 920 \
  --launch-arg physics_rate:=$rate --robots $robots
echo "$tag exit=$?" >> docs/status/evidence/r106-gait-isaac-rate-2026-12-08/progress.txt
