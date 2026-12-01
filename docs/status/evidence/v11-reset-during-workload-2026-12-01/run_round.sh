#!/bin/bash
# V11: reset during a running Nav2 workload through the concurrent coordinator, per backend; one lock hold per job.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v11-reset-during-workload-20261201
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"
source "$HERE/scripts/ssd_env.sh" >/dev/null; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
LOCK="$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock"
for case in ${CASES:-mujoco_1 pybullet_1 gazebo_1 isaac_1 mujoco_2 pybullet_2}; do
  backend=${case%_*}; out="$RUN/$case"
  [ -s "$out.report.json" ] || flock -w 1800 "$LOCK" timeout --signal=INT 1500 python3 "$DIR/reset_probe.py" \
    --spec "$DIR/$backend.json" --output "$out" --report "$out.report.json" > "$out.stdout" 2> "$out.stderr"
  echo "$case exit=$? $(tail -1 "$out.stdout" 2>/dev/null)" >> "$DIR/progress.txt"; sleep 3
done
echo ALLDONE >> "$DIR/progress.txt"
