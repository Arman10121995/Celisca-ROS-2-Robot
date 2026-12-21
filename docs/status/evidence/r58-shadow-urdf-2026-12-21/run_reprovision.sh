#!/bin/bash
# Rebuild robot_lab_utils and provision asset_shadow_bench again (after a contract change), under the lock.
DIR=$(cd "$(dirname "$0")" && pwd); HERE=/workspace/molar/ros_ws/bumperbot_ws
RUN=/workspace/molar/robot_lab_runtime/r58-shadow-urdf-20261221; mkdir -p "$RUN"; cd "$HERE"; source scripts/ssd_env.sh >/dev/null 2>&1
flock -w 7200 /workspace/molar/robot_lab_runtime/physics-qualification.lock bash -c "
  colcon build --packages-select robot_lab_utils > $RUN/build-$1.log 2>&1; echo build-$1 exit=\$? >> $DIR/progress.txt
  source install/setup.bash && python3 scripts/provision_hand_bench.py shadow > $RUN/provision-$1.json 2> $RUN/provision-$1.err
  echo provision-$1 exit=\$? >> $DIR/progress.txt"
