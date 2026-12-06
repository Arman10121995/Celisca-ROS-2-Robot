#!/bin/bash
# V7: saved-map qualifier after the gait initial-pose fix (AMCL starts at the odometry origin composed with the
# travel since spawn) and the continuous serpenoid wave through reverse: lab_snake on MuJoCo twice and PyBullet
# once, then the legged gait robots on MuJoCo. (initial-pose-only/ holds the runs before the wave fix.)
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v7-snake-localization-20261206
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
run() { # name simulator robots...
  local name=$1 sim=$2; shift 2
  [ -e "$RUN/$name" ] || flock -w 3600 "$LOCK" bash -c "python3 '$DIR/side_recorder.py' '$RUN/$name.bag' > '$RUN/$name.recorder.log' 2>&1 & rec=\$!
    python3 '$HERE/scripts/qualify_gait_saved_map.py' --output '$RUN/$name' --simulator $sim --timeout 600 --robots $* > '$RUN/$name.log' 2>&1; sleep 15; kill \$rec 2>/dev/null"
  echo "$name exit=$?" >> "$DIR/progress.txt"; sleep 3; }
run fix-mujoco-1 mujoco lab_snake
run fix-mujoco-2 mujoco lab_snake
run fix-pybullet-1 pybullet lab_snake
run fix-legged-mujoco mujoco hexapod_ros2 lab_octopod lab_centipede
echo ALLDONE >> "$DIR/progress.txt"
