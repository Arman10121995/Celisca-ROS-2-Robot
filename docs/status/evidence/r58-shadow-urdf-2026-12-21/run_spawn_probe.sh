#!/bin/bash
# The spawn probe on one backend: run_spawn_probe.sh <simulator> <tag>
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/r58-shadow-urdf-20261221; mkdir -p "$RUN" "$DIR/results"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
flock -w 7200 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 600 python3 "$HERE/scripts/run_with_launch.py" \
  --log "$RUN/$2-launch.log" --warmup 0 \
  --launch "robot_model:=asset_shadow_bench simulator:=$1 mode:=display map_name:=shadow_bench" -- \
  python3 "$DIR/spawn_probe.py" > "$DIR/results/$2.json" 2> "$RUN/$2.err"
echo "$2 exit=$? $(date -Is)" >> "$DIR/progress.txt"
