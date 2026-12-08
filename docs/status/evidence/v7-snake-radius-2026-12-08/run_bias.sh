#!/bin/bash
# lab_snake turning with a larger per-joint yaw bias (gait.yaml yaw_bias), full command (0.08 m/s, +/-0.1 rad/s) for
# 40 s on MuJoCo. Sets yaw_bias before each case and restores the file after the last one.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v7-snake-radius-20261208; mkdir -p "$RUN"
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
CFG=$HERE/src/robot_lab_robots/lab_snake/config/gait.yaml; cp "$CFG" "$RUN/gait.yaml.orig"
for case in "0.14 0.1 bias14-left" "0.14 -0.1 bias14-right" "0.21 0.1 bias21-left" "0.21 -0.1 bias21-right"; do
  set -- $case
  [ -s "$RUN/$3/result.json" ] && continue
  flock -w 7200 "$LOCK" bash -c "grep -v '^yaw_bias:' '$RUN/gait.yaml.orig' > '$CFG' && echo 'yaw_bias: $1' >> '$CFG' && \
    GAIT_CASE_DIRECTORY=$RUN/$3 GAIT_BACKEND=mujoco GAIT_ROBOT=lab_snake GAIT_SPEED=0.08 GAIT_YAW=$2 GAIT_WALK_S=40 GAIT_WALL_BUDGET=300 \
    timeout --signal=INT 400 python3 '$DIR/snake_odometry_probe.py'" > "$RUN/$3.txt" 2>&1
  echo "$3 exit=$?" >> "$DIR/progress.txt"
done
cp "$RUN/gait.yaml.orig" "$CFG"
echo "bias ALLDONE" >> "$DIR/progress.txt"
