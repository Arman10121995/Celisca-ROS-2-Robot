#!/bin/bash
# One UMI gripper arm transport cycle: run_case.sh <simulator> <tag> [cycle options]
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/r58-umi-arm-transport-20261223; mkdir -p "$RUN" "$DIR/results"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
DESC=$(ls -t /workspace/molar/robot_lab_runtime/external_assets/models/asset_umi_fer/*/robot.urdf | head -1)
flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 1200 python3 "$HERE/scripts/run_with_launch.py" \
  --log "$RUN/$2-launch.log" --warmup ${WARMUP:-30} \
  --launch "robot_model:=asset_umi_fer simulator:=$1 mode:=display map_name:=umi_fer_transport" -- \
  python3 "$HERE/scripts/hand_transport_cycle.py" umi_bench --simulator "$1" --description "$DESC" "${@:3}" > "$DIR/results/$2.json" 2> "$RUN/$2.err"
echo "$2 exit=$? description=$(basename $(dirname $DESC) | cut -c1-8) $(date -Is)" >> "$DIR/progress.txt"
