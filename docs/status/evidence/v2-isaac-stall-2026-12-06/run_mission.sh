#!/bin/bash
# V2: Bumperbot's nav_obstacle mission on Isaac after runtime writes moved to a writer thread (regression check).
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v2-isaac-stall-20261206; mkdir -p "$RUN"
source "$HERE/scripts/ssd_env.sh" >/dev/null; export ROS_DOMAIN_ID=117; cd "$HERE"
out="$RUN/isaac-nav_obstacle-1.json"
CHECK_ARGS="--seed 1" flock -w 3600 "$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock" timeout --signal=INT 2400 \
  scripts/sim_nav_mission.sh isaac bumperbot nav_obstacle "$out" > "$RUN/isaac-nav_obstacle-1.log" 2>&1
echo "mission exit=$?" >> "$DIR/progress-mission.txt"
sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$out" > "$DIR/isaac-nav_obstacle-1.json"
echo ALLDONE >> "$DIR/progress-mission.txt"
