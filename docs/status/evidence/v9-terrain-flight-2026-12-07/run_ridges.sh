#!/bin/bash
# V9 flight over generated_flight_ridges (seed 7, 6 m relief, 10 m wavelength): from the spawn pad fly low to 2 m
# out at 1.2 m above the terrain, then to 15 m out at 1.2 m above it, past a ridge that the straight segment would
# cut by 1.0-1.5 m (0.8 m was refused: inside the 0.7 m clearance sphere on the slopes; refused-0.8m/), and land there. Headings 200, 205, 225, 230 (the one ridge with such lines).
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v9-terrain-flight-20261207
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
cell() { # robot sim
  local out="$RUN/ridges-$1-$2"
  flock -w 7200 "$LOCK" timeout --signal=INT 5400 python3 "$HERE/scripts/terrain_flight_probe.py" \
    --terrain generated_flight_ridges --robot "$1" --simulator "$2" --headings "${HEADINGS:-200,205,225,230}" \
    --via 2 --distance 15 --altitude "${ALTITUDE:-1.2}" --output "$out" > "$out.txt" 2>&1
  echo "ridges $1 $2 exit=$?" >> "$DIR/progress-ridges.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$out/report.json" > "$DIR/ridges-$1-$2.json"
}
cell px4_x500 gazebo; cell px4_iris mujoco
echo ALLDONE >> "$DIR/progress-ridges.txt"
