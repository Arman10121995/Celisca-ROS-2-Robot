#!/bin/bash
# V7: the lab_snake saved-map qualifier on MuJoCo (nav_empty, goal 0.5 m ahead) with a side recorder for the
# navigation run's odometry, AMCL and truth streams. One lock hold.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v7-snake-localization-20261206
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
name=${NAME:-mujoco-1}
flock -w 3600 "$LOCK" bash -c "python3 '$DIR/side_recorder.py' '$RUN/$name.bag' > '$RUN/$name.recorder.log' 2>&1 & rec=\$!
  python3 '$HERE/scripts/qualify_gait_saved_map.py' --output '$RUN/$name' --simulator ${SIM:-mujoco} --timeout 600 --robots lab_snake \
    > '$RUN/$name.log' 2>&1; sleep 15; kill \$rec 2>/dev/null"
echo "$name exit=$?" >> "$DIR/progress.txt"
