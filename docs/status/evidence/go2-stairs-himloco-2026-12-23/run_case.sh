#!/bin/bash
# One Go2 stairs screen on MuJoCo: run_case.sh <tag> <map> <rise> <speed> <policy> [screen options]
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/go2-stairs-himloco-20261223; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 1200 python3 "$HERE/scripts/run_with_launch.py" \
  --log "$RUN/$1-launch.log" --warmup 20 \
  --launch "robot_model:=unitree_go2 simulator:=mujoco mode:=loc map_name:=$2 legged_policy:=$5 spawn_x:=-7.5 spawn_y:=-4.0" -- \
  python3 "$HERE/scripts/screen_stairs.py" --hold-line --speed "$4" --rise "$3" "${@:6}" --out "$DIR/results/$1.json" > "$RUN/$1.out" 2>&1
echo "$1 map=$2 speed=$4 policy=$5 exit=$? $(date -Is)" >> "$DIR/progress.txt"
