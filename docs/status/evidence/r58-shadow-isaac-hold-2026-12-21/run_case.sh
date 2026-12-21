#!/bin/bash
# One Shadow bench cycle: run_case.sh <simulator> <tag>, through the unchanged December 17 hand_cycle.py.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/r58-shadow-isaac-hold-20261221; mkdir -p "$RUN" "$DIR/results"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
flock -w 14400 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 900 python3 "$HERE/scripts/run_with_launch.py" \
  --log "$RUN/$2-launch.log" --warmup ${WARMUP:-30} \
  --launch "robot_model:=asset_shadow_bench simulator:=$1 mode:=display map_name:=shadow_bench" -- \
  python3 "$HERE/docs/status/evidence/r58-leap-urdf-2026-12-17/hand_cycle.py" shadow_bench > "$DIR/results/$2.json" 2> "$RUN/$2.err"
echo "$2 exit=$? $(date -Is)" >> "$DIR/progress.txt"
