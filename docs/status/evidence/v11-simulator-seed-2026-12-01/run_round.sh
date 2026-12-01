#!/bin/bash
# V11: the coordinator applies the job seed to Gazebo (sim_seed) - the November 22 Gazebo Nav2 job, run twice.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v11-simulator-seed-20261201
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"
source "$HERE/scripts/ssd_env.sh" >/dev/null; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
LOCK="$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock"
for name in ${CASES:-gazebo_1 gazebo_2}; do
  flock -w 1800 "$LOCK" timeout --signal=INT 1200 ros2 run robot_lab_benchmark robot-lab-concurrent "$DIR/gazebo_alone.json" \
    --output "$RUN/$name" --parallel 1 > "$RUN/$name.stdout" 2> "$RUN/$name.stderr"
  echo "$name exit=$?" >> "$DIR/progress.txt"
done
echo ALLDONE >> "$DIR/progress.txt"
