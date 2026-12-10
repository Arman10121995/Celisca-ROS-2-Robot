#!/bin/bash
# One Allegro bench cycle: run_case.sh <simulator> <tag>
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/r58-allegro-urdf-20261210; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
flock -w 7200 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 900 python3 "$HERE/scripts/run_with_launch.py" \
  --log "$RUN/$2-launch.log" --warmup ${WARMUP:-30} \
  --launch "robot_model:=asset_allegro_bench simulator:=$1 mode:=display map_name:=allegro_bench" -- \
  python3 "$DIR/allegro_cycle.py" > "$RUN/$2.json" 2> "$RUN/$2.err"
echo "$2 exit=$?" >> "$DIR/progress.txt"
