#!/bin/bash
# lab_snake saved-map qualifier on PyBullet with the fixed-grid virtual scan, yaw_bias 0.14 and the 1.2 m radius
# (November 20 PyBullet budgets: --map-timeout 400, --timeout 900). One run.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v7-snake-radius-20261208
DIR=$(cd "$(dirname "$0")" && pwd); export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
[ -e "$RUN/fixscan-pybullet-1" ] || flock -w 3600 "$LOCK" python3 "$HERE/scripts/qualify_gait_saved_map.py" --output "$RUN/fixscan-pybullet-1" \
  --simulator pybullet --timeout 900 --map-timeout 400 --robots lab_snake > "$RUN/fixscan-pybullet-1.log" 2>&1
echo "fixscan-pybullet-1 exit=$?" >> "$DIR/progress.txt"
