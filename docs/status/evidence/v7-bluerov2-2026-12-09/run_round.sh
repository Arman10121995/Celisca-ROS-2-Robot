#!/bin/bash
# V7: the BlueROV2 Heavy (asset_bluerov2_heavy, MIT meshes) on Gazebo marine_tank, three runs of the lab ROV probe with
# strafe and descent phases (rov_probe.py here) through the marine case runner.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v7-bluerov2-20261209
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"
source "$HERE/scripts/ssd_env.sh" >/dev/null; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
export ROS_DOMAIN_ID=117 MARINE_MODEL=asset_bluerov2_heavy; LOCK="$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock"
for i in 1 2 3; do
  [ -s "$RUN/gazebo-$i/result.json" ] || flock -w 14400 "$LOCK" python3 "$DIR/run_case.py" gazebo "$RUN/gazebo-$i"
  echo "gazebo-$i exit=$?" >> "$DIR/progress.txt"
  [ -s "$RUN/gazebo-$i/result.json" ] && sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/gazebo-$i/result.json" > "$DIR/gazebo-$i-result.json"
  sleep 3
done
echo ALLDONE >> "$DIR/progress.txt"
