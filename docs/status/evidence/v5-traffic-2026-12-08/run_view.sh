#!/bin/bash
# V5 traffic, fifth round: view-aware vehicle tracks (clipped cluster ends ignored) and walkway lines in the history;
# under the lock: tracker/walkway/planner unit
# tests, the adapter build, then three flights (view-1..3).
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v5-traffic-20261208
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_adapter && source install/setup.bash && python3 -m pytest -q src/robot_lab_utils/test/test_aerial_tracking.py src/robot_lab_adapter/test/test_aerial_floor_filter.py src/robot_lab_adapter/test/test_px4_walkway_scan.py src/robot_lab_adapter/test/test_aerial_planning_interrupts.py" > "$RUN/view-tests-build.log" 2>&1
status=$?; echo "view-tests-build exit=$status" >> "$DIR/progress.txt"
[ $status = 0 ] || { echo "view ALLDONE" >> "$DIR/progress.txt"; exit 1; }
source "$HERE/install/setup.bash"
for i in 1 2 3; do
  flock -w 14400 "$LOCK" timeout --signal=INT 1800 python3 "$HERE/scripts/qualify_drone_moving.py" --map aerial_moving_traffic \
    --traffic --output "$RUN/view-$i" > "$RUN/view-$i.txt" 2>&1
  echo "view-$i exit=$?" >> "$DIR/progress.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/view-$i/report.json" > "$DIR/view-$i-report.json"
done
echo "view ALLDONE" >> "$DIR/progress.txt"
