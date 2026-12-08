#!/bin/bash
# V7: lab_snake saved-map qualifier on MuJoCo (nav_empty, goal 0.5 m ahead), the December 6/7 protocol, with yaw_bias
# 0.14 (gait.yaml) and the snake planner's minimum turning radius 1.2 m (gait_pipeline.py). Unit tests first; three
# runs, one lock hold each.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v7-snake-radius-20261208
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 3600 "$LOCK" python3 -m pytest -q "$HERE/src/robot_lab_bringup/test/test_serpentine_contract.py" > "$RUN/tests.log" 2>&1
echo "tests exit=$?" >> "$DIR/progress.txt"
for name in ${NAMES:-nav-mujoco-1 nav-mujoco-2 nav-mujoco-3}; do
  [ -e "$RUN/$name" ] || flock -w 3600 "$LOCK" python3 "$HERE/scripts/qualify_gait_saved_map.py" --output "$RUN/$name" \
    --simulator mujoco --timeout 600 --robots lab_snake > "$RUN/$name.log" 2>&1
  echo "$name exit=$?" >> "$DIR/progress.txt"; sleep 3
done
echo "nav ALLDONE" >> "$DIR/progress.txt"
