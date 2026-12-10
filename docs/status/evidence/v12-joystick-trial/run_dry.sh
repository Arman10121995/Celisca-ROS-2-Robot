#!/bin/bash
# V12 dry run (no gamepad): Bumperbot on MuJoCo nav_empty, dry_run_feed.py standing in for the GUI.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v12-joystick-dry-20261210; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
flock -w 3600 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 600 python3 "$HERE/scripts/run_with_launch.py" \
  --log "$RUN/launch.log" --warmup 30 --launch "robot_model:=bumperbot simulator:=mujoco mode:=display map_name:=nav_empty" -- \
  python3 "$DIR/dry_run_feed.py" "$RUN/trial" > "$RUN/feed.log" 2>&1
echo "dry exit=$?" >> "$DIR/progress.txt"
