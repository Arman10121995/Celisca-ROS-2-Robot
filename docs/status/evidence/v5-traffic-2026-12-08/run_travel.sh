#!/bin/bash
# V5 traffic, fourth round: walkway lines from each track's observed travel (not its Kalman velocity), on the 50 m field;
# under the lock: tracker/walkway/planner unit
# tests, the adapter build, then three flights (travel-1..3).
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v5-traffic-20261208
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_adapter && source install/setup.bash && python3 -m pytest -q src/robot_lab_utils/test/test_aerial_tracking.py src/robot_lab_adapter/test/test_aerial_floor_filter.py src/robot_lab_adapter/test/test_px4_walkway_scan.py src/robot_lab_adapter/test/test_aerial_planning_interrupts.py" > "$RUN/travel-tests-build.log" 2>&1
status=$?; echo "travel-tests-build exit=$status" >> "$DIR/progress.txt"
[ $status = 0 ] || { echo "travel ALLDONE" >> "$DIR/progress.txt"; exit 1; }
source "$HERE/install/setup.bash"
for i in 1 2 3; do
  flock -w 14400 "$LOCK" timeout --signal=INT 1800 python3 "$HERE/scripts/qualify_drone_moving.py" --map aerial_moving_traffic \
    --traffic --output "$RUN/travel-$i" > "$RUN/travel-$i.txt" 2>&1
  echo "travel-$i exit=$?" >> "$DIR/progress.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/travel-$i/report.json" > "$DIR/travel-$i-report.json"
done
echo "travel ALLDONE" >> "$DIR/progress.txt"
