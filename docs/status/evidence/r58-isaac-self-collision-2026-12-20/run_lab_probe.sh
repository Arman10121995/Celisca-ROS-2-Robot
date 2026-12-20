#!/bin/bash
# The lab thumb probe with block truth on one backend: run_lab_probe.sh <simulator> [tag] [candidate json]
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/r58-isaac-self-collision-20261220; mkdir -p "$RUN" "$DIR/results"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
T=lab-${2:-$1}
flock -w 7200 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 1200 python3 "$HERE/scripts/run_with_launch.py" \
  --log "$RUN/$T-launch.log" --warmup ${WARMUP:-30} \
  --launch "robot_model:=asset_leap_bench simulator:=$1 mode:=display map_name:=leap_bench" -- \
  python3 "$DIR/lab_thumb_block_probe.py" ${3:+"$3"} > "$DIR/results/$T.json" 2> "$RUN/$T.err"
echo "$T exit=$? $(date -Is)" >> "$DIR/progress.txt"
