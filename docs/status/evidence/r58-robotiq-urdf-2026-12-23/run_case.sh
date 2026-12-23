#!/bin/bash
# One Robotiq 2F-85 bench cycle judged by truth: run_case.sh <simulator> <tag>
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd); E=$HERE/docs/status/evidence
RUN=/workspace/molar/robot_lab_runtime/r58-robotiq-round-20261223; mkdir -p "$RUN" "$DIR/results"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
DESC=$(ls -t /workspace/molar/robot_lab_runtime/external_assets/models/asset_robotiq_bench/*/robot.urdf | head -1)
WARMUP=30; [ "$1" = isaac ] && WARMUP=60
flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 1200 python3 "$HERE/scripts/run_with_launch.py" \
  --log "$RUN/$2-launch.log" --warmup $WARMUP \
  --launch "robot_model:=asset_robotiq_bench simulator:=$1 mode:=display map_name:=robotiq_bench" -- \
  python3 "$E/r58-isaac-self-collision-2026-12-20/cycle_candidate.py" --module robotiq_bench --simulator $1 > "$DIR/results/$2.json" 2> "$RUN/$2.err"
echo "$2 exit=$? description=$(basename $(dirname $DESC) | cut -c1-8) $(grep -ao 'Imported source robot mass: [0-9.]*' "$RUN/$2-launch.log" | tail -1) $(date -Is)" >> "$DIR/progress.txt"
