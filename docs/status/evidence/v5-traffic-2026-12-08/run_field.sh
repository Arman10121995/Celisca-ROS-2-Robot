#!/bin/bash
# V5 traffic, third round: the same flights on the 50 m traffic field (the 30 m field's edge left the high camera
# without valid depth near the goal). Under the lock: the map/registry build, then three flights (field-1..3).
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v5-traffic-20261208
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_maps robot_lab_registry" > "$RUN/field-build.log" 2>&1
status=$?; echo "field-build exit=$status" >> "$DIR/progress.txt"
[ $status = 0 ] || { echo "field ALLDONE" >> "$DIR/progress.txt"; exit 1; }
source "$HERE/install/setup.bash"
for i in 1 2 3; do
  flock -w 14400 "$LOCK" timeout --signal=INT 1800 python3 "$HERE/scripts/qualify_drone_moving.py" --map aerial_moving_traffic \
    --traffic --output "$RUN/field-$i" > "$RUN/field-$i.txt" 2>&1
  echo "field-$i exit=$?" >> "$DIR/progress.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/field-$i/report.json" > "$DIR/field-$i-report.json"
done
echo "field ALLDONE" >> "$DIR/progress.txt"
