#!/bin/bash
# V5: the moving-obstacle flight (scripts/qualify_drone_moving.py, Gazebo X500 RGB-D, RTAB-Map, observed obstacles)
# on aerial_moving_traffic with --traffic: a car at 4 m/s and a group of five people cross the route. Under the lock:
# the tracker unit tests, the map/bringup/registry build, then three flights.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v5-traffic-20261208
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 "$LOCK" bash -c "cd $HERE && source install/setup.bash && python3 -m pytest -q src/robot_lab_utils/test/test_aerial_tracking.py src/robot_lab_adapter/test/test_aerial_floor_filter.py src/robot_lab_adapter/test/test_px4_walkway_scan.py && colcon build --packages-select robot_lab_maps robot_lab_bringup robot_lab_registry" > "$RUN/tests-build.log" 2>&1
status=$?; echo "tests-build exit=$status" >> "$DIR/progress.txt"
[ $status = 0 ] || { echo ALLDONE >> "$DIR/progress.txt"; exit 1; }
source "$HERE/install/setup.bash"
for i in ${RUNS:-1 2 3}; do
  flock -w 14400 "$LOCK" timeout --signal=INT 1800 python3 "$HERE/scripts/qualify_drone_moving.py" --map aerial_moving_traffic \
    --traffic --output "$RUN/run-$i" > "$RUN/run-$i.txt" 2>&1
  echo "run-$i exit=$?" >> "$DIR/progress.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/run-$i/report.json" > "$DIR/run-$i-report.json"
done
echo ALLDONE >> "$DIR/progress.txt"
