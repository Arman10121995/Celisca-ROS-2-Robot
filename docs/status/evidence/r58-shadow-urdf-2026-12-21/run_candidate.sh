#!/bin/bash
# One Shadow bench cycle with a candidate grasp: run_candidate.sh <simulator> <tag> '<{"stages": [...], "seconds": [...]}>'
# through the December 20 cycle_candidate.py and the unchanged December 17 hand_cycle.py.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/r58-shadow-urdf-20261221; mkdir -p "$RUN" "$DIR/results/candidates"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
flock -w 7200 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 900 python3 "$HERE/scripts/run_with_launch.py" \
  --log "$RUN/candidate-$2-launch.log" --warmup ${WARMUP:-30} \
  --launch "robot_model:=asset_shadow_bench simulator:=$1 mode:=display map_name:=shadow_bench" -- \
  python3 "$HERE/docs/status/evidence/r58-isaac-self-collision-2026-12-20/cycle_candidate.py" --module shadow_bench "$3" \
  > "$DIR/results/candidates/$2.json" 2> "$RUN/candidate-$2.err"
echo "candidate-$2 exit=$? $(date -Is)" >> "$DIR/progress.txt"
