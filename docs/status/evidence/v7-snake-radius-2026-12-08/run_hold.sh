#!/bin/bash
# lab_snake with wheel supports held 0.3 s after their last contact (serpentine_odometry.py SUPPORT_HOLD_S):
# two PyBullet saved-map runs (--map-timeout 400, --timeout 900) and one MuJoCo regression run.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v7-snake-radius-20261208
DIR=$(cd "$(dirname "$0")" && pwd); export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for case in "pybullet hold-pybullet-1" "pybullet hold-pybullet-2" "mujoco hold-mujoco-1"; do
  set -- $case
  extra=""; [ $1 = pybullet ] && extra="--timeout 900 --map-timeout 400"; [ $1 = mujoco ] && extra="--timeout 600"
  [ -e "$RUN/$2" ] || flock -w 3600 "$LOCK" python3 "$HERE/scripts/qualify_gait_saved_map.py" --output "$RUN/$2" \
    --simulator $1 $extra --robots lab_snake > "$RUN/$2.log" 2>&1
  echo "$2 exit=$?" >> "$DIR/progress.txt"; sleep 3
done
echo "hold ALLDONE" >> "$DIR/progress.txt"
