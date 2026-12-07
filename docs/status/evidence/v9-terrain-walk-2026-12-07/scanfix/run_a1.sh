#!/bin/bash
HERE=/workspace/molar/ros_ws/bumperbot_ws; OUT=/workspace/molar/robot_lab_runtime/v9-terrain-walk-20261207-scanfix/unitree_a1
mkdir -p "$(dirname "$OUT")"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
flock -w 7200 "$LOCK" timeout --signal=INT 3600 python3 "$HERE/scripts/terrain_drive_probe.py" --terrain generated_hills \
  --robot unitree_a1 --mode slam --simulators mujoco --headings 0,90,225,315 --distance 8 --output "$OUT" > "$OUT-mujoco.txt" 2>&1
flock -w 7200 "$LOCK" timeout --signal=INT 1200 python3 "$HERE/scripts/terrain_drive_probe.py" --terrain generated_hills \
  --flat nav_empty --robot unitree_a1 --mode slam --simulators mujoco --headings 0 --distance 5 --output "$OUT" >> "$OUT-mujoco.txt" 2>&1
echo DONE >> "$OUT-mujoco.txt"
