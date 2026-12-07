#!/bin/bash
# V5: PX4 with the PyBullet plant (px4_iris, simulator:=pybullet): the November 13 aerial_course route (takeoff check,
# takeoff, 5 m checked route, landing) three times, then the V9 terrain-flight protocol (generated_hills four lines,
# generated_flight_ridges four routes over a ridge at 1.2 m).
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v5-pybullet-flight-20261207
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
step() { local name=$1; shift; flock -w 7200 "$LOCK" timeout --signal=INT 5400 "$@" > "$RUN/$name.txt" 2>&1; echo "$name exit=$?" >> "$DIR/progress.txt"; }
for i in ${COURSE_RUNS:-2 3}; do
  step course-$i python3 "$HERE/scripts/qualify_drone_moving.py" --robot px4_iris --simulator pybullet --map aerial_course \
    --plain --goal -35 -40 2.0 --output "$RUN/course-$i"
done
step hills python3 "$HERE/scripts/terrain_flight_probe.py" --terrain generated_hills --robot px4_iris --simulator pybullet \
  --output "$RUN/hills"
step ridges python3 "$HERE/scripts/terrain_flight_probe.py" --terrain generated_flight_ridges --robot px4_iris \
  --simulator pybullet --headings 200,205,225,230 --via 2 --distance 15 --altitude 1.2 --output "$RUN/ridges"
echo ALLDONE >> "$DIR/progress.txt"
