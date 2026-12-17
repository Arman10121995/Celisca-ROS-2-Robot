#!/bin/bash
# The thumb probe on one backend: run_thumb_probe.sh <simulator> [tag] [variants json]
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/r58-leap-urdf-20261217; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
flock -w 7200 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 1200 python3 "$HERE/scripts/run_with_launch.py" \
  --log "$RUN/thumb-${2:-$1}-launch.log" --warmup ${WARMUP:-30} \
  --launch "robot_model:=asset_leap_bench simulator:=$1 mode:=display map_name:=leap_bench" -- \
  python3 "$DIR/thumb_probe.py" ${3:+"$3"} > "$RUN/thumb-${2:-$1}.json" 2> "$RUN/thumb-${2:-$1}.err"
echo "thumb-${2:-$1} exit=$?" >> "$DIR/progress.txt"
