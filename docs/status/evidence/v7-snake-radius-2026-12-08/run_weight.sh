#!/bin/bash
# lab_snake with wheel supports held 0.3 s after their last contact, a serpentine Arm rule (3 loaded wheels carrying
# 90 % of the weight) and up to two outlier wheels dropped from the rolling fit:
# each joint sample matched to its own IMU sample, and the rolling fit weighted by wheel load: two PyBullet saved-map runs (--map-timeout 400,
# --timeout 900) and two MuJoCo regression runs. Tests first.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v7-snake-radius-20261208
DIR=$(cd "$(dirname "$0")" && pwd); export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 3600 "$LOCK" env PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q "$HERE/src/robot_lab_bringup/test/test_serpentine_contract.py" > "$RUN/weight-tests.log" 2>&1
echo "weight-tests exit=$?" >> "$DIR/progress.txt"
for case in "pybullet weight-pybullet-1" "pybullet weight-pybullet-2" "mujoco weight-mujoco-1" "mujoco weight-mujoco-2"; do
  set -- $case
  extra=""; [ $1 = pybullet ] && extra="--timeout 900 --map-timeout 400"; [ $1 = mujoco ] && extra="--timeout 600"
  [ -e "$RUN/$2" ] || flock -w 3600 "$LOCK" python3 "$HERE/scripts/qualify_gait_saved_map.py" --output "$RUN/$2" \
    --simulator $1 $extra --robots lab_snake > "$RUN/$2.log" 2>&1
  echo "$2 exit=$?" >> "$DIR/progress.txt"; sleep 3
done
echo "weight ALLDONE" >> "$DIR/progress.txt"
