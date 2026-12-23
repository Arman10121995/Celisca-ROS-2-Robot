#!/bin/bash
# One Go2 stairs screen: run_case.sh <simulator> <tag> <map> <mode> <spawn x> <rise> <speed> [screen options]
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/go2-stairs-backends-20261223; mkdir -p "$RUN" "$DIR/results"; export ROS_DOMAIN_ID=117
P=/workspace/molar/robot_lab_runtime/go2-rl-lab-policy/go2_moe_cts
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 1500 python3 "$HERE/scripts/run_with_launch.py" \
  --log "$RUN/$2-launch.log" --warmup $([ $1 = isaac ] && echo 60 || echo 25) \
  --launch "robot_model:=unitree_go2 simulator:=$1 mode:=$4 map_name:=$3 legged_policy:=$P spawn_x:=$5 spawn_y:=-4.0" -- \
  python3 "$HERE/scripts/screen_stairs.py" --hold-line --rise "$6" --speed "$7" "${@:8}" --out "$DIR/results/$2.json" > "$RUN/$2.out" 2>&1
echo "$2 simulator=$1 map=$3 speed=$7 exit=$? $(date -Is)" >> "$DIR/progress.txt"
