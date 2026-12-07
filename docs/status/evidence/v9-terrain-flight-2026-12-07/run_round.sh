#!/bin/bash
# V9 flight over generated_hills: Flight mode from the spawn pad (takeoff check, takeoff), a planned route to a
# point 8 m out on headings 0, 90, 225, 315 at 1.5 m above the terrain there, then a landing on the hillside
# (scripts/terrain_flight_probe.py). PX4 X500 on Gazebo, PX4 Iris on the MuJoCo plant.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v9-terrain-flight-20261207
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
cell() { # robot sim
  local out="$RUN/$1-$2"
  flock -w 7200 "$LOCK" timeout --signal=INT 5400 python3 "$HERE/scripts/terrain_flight_probe.py" --terrain generated_hills \
    --robot "$1" --simulator "$2" --headings "${HEADINGS:-0,90,225,315}" --output "$out" > "$out.txt" 2>&1
  echo "$1 $2 exit=$?" >> "$DIR/progress.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$out/report.json" > "$DIR/$1-$2.json"
}
cell px4_x500 gazebo; cell px4_iris mujoco
echo ALLDONE >> "$DIR/progress.txt"
