#!/bin/bash
# One bench cycle with a candidate grasp: run_cycle.sh <simulator> <tag> <cycle_candidate.py arguments...>   (HAND=allegro for the Allegro bench)
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/r58-isaac-self-collision-20261220; mkdir -p "$RUN" "$DIR/results/cycles"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
flock -w 7200 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 900 python3 "$HERE/scripts/run_with_launch.py" \
  --log "$RUN/cycle-$2-launch.log" --warmup ${WARMUP:-30} \
  --launch "robot_model:=asset_${HAND:-leap}_bench simulator:=$1 mode:=display map_name:=${HAND:-leap}_bench" -- \
  python3 "$DIR/cycle_candidate.py" "${@:3}" > "$DIR/results/cycles/$2.json" 2> "$RUN/cycle-$2.err"
echo "cycle-$2 exit=$? $(date -Is)" >> "$DIR/progress.txt"
