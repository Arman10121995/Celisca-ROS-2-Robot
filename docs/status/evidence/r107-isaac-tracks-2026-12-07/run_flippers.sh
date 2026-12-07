#!/bin/bash
# Isaac flipper servos (2026-12-07): the November 21 step, flight and up-and-over cases with the strong-flipper
# vehicle (and the 4 Nm variant at the step), through the r107-tracks-backends-2026-11-21 scripts.
HERE=/workspace/molar/ros_ws/bumperbot_ws; P=$HERE/docs/status/evidence/r107-tracks-backends-2026-11-21
RUN=/workspace/molar/robot_lab_runtime/r107-isaac-tracks-20261207/flippers; DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"
export ROS_DOMAIN_ID=117; source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
step() { local name=$1; shift; flock -w 7200 "$LOCK" "$@" > "$RUN/$name.txt" 2>&1; echo "$name exit=$?" >> "$DIR/progress-flippers.txt"; }
step stairs-auto-1 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/stairs-auto-1" auto
step stairs-auto-2 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/stairs-auto-2" auto
step stairs-fixed bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/stairs-fixed" fixed
step stairs-4nm-auto bash "$P/stairs_case.sh" isaac lab_tracked_articulated "$RUN/stairs-4nm-auto" auto
step flight-1 bash "$P/course_case.sh" isaac terrain_stairs_flight -7.3 -4.0 0.0 "$RUN/flight-1" 100
step over-1 bash "$P/course_case.sh" isaac terrain_stairs_over -7.3 -4.0 0.0 "$RUN/over-1" 180 6.0
for c in stairs-auto-1 stairs-auto-2 stairs-fixed stairs-4nm-auto; do python3 "$P/stairs_crossing.py" "$RUN/$c" >> "$DIR/progress-flippers.txt" 2>&1; done
echo ALLDONE >> "$DIR/progress-flippers.txt"
