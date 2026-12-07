#!/bin/bash
# V7: lab_snake saved-map qualifier on MuJoCo (nav_empty, goal 0.5 m ahead), the December 6 protocol, with the snake's
# RPP approach floor raised from 0.005 to 0.025 m/s (gait_pipeline.py). Three runs, one lock hold each.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v7-snake-approach-20261207
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for name in ${NAMES:-floor-mujoco-1 floor-mujoco-2 floor-mujoco-3}; do
  [ -e "$RUN/$name" ] || flock -w 3600 "$LOCK" python3 "$HERE/scripts/qualify_gait_saved_map.py" --output "$RUN/$name" \
    --simulator mujoco --timeout 600 --robots lab_snake > "$RUN/$name.log" 2>&1
  echo "$name exit=$?" >> "$DIR/progress.txt"; sleep 3
done
echo ALLDONE >> "$DIR/progress.txt"
