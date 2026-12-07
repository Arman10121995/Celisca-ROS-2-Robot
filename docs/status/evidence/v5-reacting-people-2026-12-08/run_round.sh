#!/bin/bash
# V5: the November 22 moving-walker flight (scripts/qualify_drone_moving.py, Gazebo X500 RGB-D, RTAB-Map, observed
# obstacles) on aerial_moving_reactive with --reactive-walkers: walker 0 stops and walker 1 turns back when the drone
# comes within 3 m. Three runs. Rebuilds the map and registry packages first, under the lock.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v5-reacting-people-20261208
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_maps robot_lab_bringup robot_lab_registry" > "$RUN/build.log" 2>&1
echo "build exit=$?" >> "$DIR/progress.txt"
source "$HERE/install/setup.bash"
for i in ${RUNS:-1 2 3}; do
  flock -w 14400 "$LOCK" timeout --signal=INT 1800 python3 "$HERE/scripts/qualify_drone_moving.py" --map aerial_moving_reactive \
    --reactive-walkers --output "$RUN/run-$i" > "$RUN/run-$i.txt" 2>&1
  echo "run-$i exit=$?" >> "$DIR/progress.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/run-$i/report.json" > "$DIR/run-$i-report.json"
done
echo ALLDONE >> "$DIR/progress.txt"
