#!/bin/bash
# One arm transport cycle: run_case.sh <simulator> <tag> [hand], through scripts/hand_transport_cycle.py
# (CYCLE_ARGS adds its options).
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=/workspace/molar/robot_lab_runtime/r58-shadow-arm-transport-20261223/hold-trace; HAND=${3:-shadow}
RUN=/workspace/molar/robot_lab_runtime/r58-shadow-arm-transport-20261223/hold-trace; mkdir -p "$RUN" "$DIR/results"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
DESC=$(ls -t /workspace/molar/robot_lab_runtime/external_assets/models/asset_${HAND}_ur10e/*/robot.urdf | head -1)
flock -w 14400 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 1200 python3 "$HERE/scripts/run_with_launch.py" \
  --log "$RUN/$2-launch.log" --warmup ${WARMUP:-30} \
  --launch "robot_model:=asset_${HAND}_ur10e simulator:=$1 mode:=display map_name:=${HAND}_ur10e_transport" -- \
  python3 "$DIR/cycle_trace.py" ${HAND}_bench --simulator "$1" --description "$DESC" ${CYCLE_ARGS:-} > "$DIR/results/$2.json" 2> "$RUN/$2.err"
echo "$2 exit=$? args=[${CYCLE_ARGS:-}] description=$(basename $(dirname $DESC) | cut -c1-8) $(date -Is)" >> "$DIR/progress.txt"
