#!/bin/bash
# The close trace on one backend: run_close_trace.sh <simulator> <tag> [candidate JSON]
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/r58-shadow-urdf-20261221; mkdir -p "$RUN" "$DIR/results/traces"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
flock -w 7200 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 600 python3 "$HERE/scripts/run_with_launch.py" \
  --log "$RUN/trace-$2-launch.log" --warmup ${WARMUP:-30} \
  --launch "robot_model:=asset_shadow_bench simulator:=$1 mode:=display map_name:=shadow_bench" -- \
  python3 "$DIR/isaac_design/close_trace.py" "${@:3}" > "$DIR/results/traces/$2.json" 2> "$RUN/trace-$2.err"
echo "trace-$2 exit=$? $(date -Is)" >> "$DIR/progress.txt"
