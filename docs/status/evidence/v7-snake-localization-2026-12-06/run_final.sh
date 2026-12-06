#!/bin/bash
# V7: lab_snake saved-map qualifier on MuJoCo (nav_empty, goal 0.5 m ahead) with all three changes: AMCL starts at
# the current pose, the serpenoid wave stays continuous through reverse, and the snake goal checker is 0.10 m /
# 0.12 rad inside the 0.15 m / 0.15 rad contract (the committed configuration; reeds-shepp/). Three runs, one lock
# hold each, with the side recorder. forward-only/ came from this script while gait_pipeline planned DUBIN forward-only.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v7-snake-localization-20261206
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for name in ${NAMES:-final-mujoco-1 final-mujoco-2 final-mujoco-3}; do
  [ -e "$RUN/$name" ] || flock -w 3600 "$LOCK" bash -c "python3 '$DIR/side_recorder.py' '$RUN/$name.bag' > '$RUN/$name.recorder.log' 2>&1 & rec=\$!
    python3 '$HERE/scripts/qualify_gait_saved_map.py' --output '$RUN/$name' --simulator mujoco --timeout 600 --robots lab_snake \
      > '$RUN/$name.log' 2>&1; sleep 15; kill \$rec 2>/dev/null"
  echo "$name exit=$?" >> "$DIR/progress.txt"; sleep 3
done
echo ALLDONE >> "$DIR/progress.txt"
