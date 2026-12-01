#!/bin/bash
# V7: fleet reset during a running fleet Nav2 workload (fleet_demo: alpha Bumperbot, beta labbot; Gazebo nav_empty) through the coordinator.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v7-fleet-reset-during-mission-20261201
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"
source "$HERE/scripts/ssd_env.sh" >/dev/null; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
LOCK="$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock"
for case in ${CASES:-fleet_1 fleet_2 fleet_3}; do
  out="$RUN/$case"
  [ -s "$out.report.json" ] || flock -w 1800 "$LOCK" timeout --signal=INT 1500 python3 "$DIR/reset_probe.py" \
    --spec "$DIR/fleet.json" --output "$out" --report "$out.report.json" > "$out.stdout" 2> "$out.stderr"
  echo "$case exit=$? $(tail -1 "$out.stdout" 2>/dev/null | cut -c1-200)" >> "$DIR/progress.txt"; sleep 3
done
echo ALLDONE >> "$DIR/progress.txt"
