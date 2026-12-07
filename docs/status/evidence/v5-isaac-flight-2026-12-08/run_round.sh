#!/bin/bash
# V5: PX4 with the Isaac Sim plant (px4_iris, simulator:=isaac; px4_isaac_plant.py + robot_lab_isaac/px4_isaac_server.py):
# the aerial_course route (takeoff check, takeoff, checked route, landing) three times, then the V9 terrain-flight
# protocol (generated_hills four lines, generated_flight_ridges four routes over a ridge at 1.2 m), as on PyBullet.
# The launch/registry edits (apply_launch_edits.py) were applied by hand on 2026-12-08 after the first round's guard
# matched an unrelated line and skipped them (first-guard-skip/). Rebuilds under the lock; stops after a failed first course.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v5-isaac-flight-20261208
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock

flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_adapter robot_lab_isaac robot_lab_robots robot_lab_registry" > "$RUN/build.log" 2>&1
echo "build exit=$?" >> "$DIR/progress.txt"
source "$HERE/install/setup.bash"
step() { local name=$1; shift; flock -w 7200 "$LOCK" timeout --signal=INT 5400 "$@" > "$RUN/$name.txt" 2>&1; echo "$name exit=$?" >> "$DIR/progress.txt"; }
for i in ${COURSE_RUNS:-1 2 3}; do
  [ "$i" != 1 ] && ! grep -q "course-1 exit=0" "$DIR/progress.txt" && break
  step course-$i python3 "$HERE/scripts/qualify_drone_moving.py" --robot px4_iris --simulator isaac --map aerial_course \
    --plain --goal -35 -40 2.0 --output "$RUN/course-$i"
done
grep -q "course-1 exit=0" "$DIR/progress.txt" && {
step hills python3 "$HERE/scripts/terrain_flight_probe.py" --terrain generated_hills --robot px4_iris --simulator isaac \
  --output "$RUN/hills"
step ridges python3 "$HERE/scripts/terrain_flight_probe.py" --terrain generated_flight_ridges --robot px4_iris \
  --simulator isaac --headings 200,205,225,230 --via 2 --distance 15 --altitude 1.2 --output "$RUN/ridges"
}
echo ALLDONE >> "$DIR/progress.txt"
