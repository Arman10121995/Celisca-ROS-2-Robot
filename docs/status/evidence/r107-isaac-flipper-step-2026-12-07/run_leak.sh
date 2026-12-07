#!/bin/bash
# R10.7: Isaac track law with the stopped-belt traction leak (TrackDrive.stopped_bias_leak_s 1 s) on top of the pose-difference
# angular rate and flipper joint rates. The step with automatic flippers three times, fixed flippers,
# the five-step flight and up-and-over, then the flat probe and a Nav2 goal as regression checks.
HERE=/workspace/molar/ros_ws/bumperbot_ws; P=$HERE/docs/status/evidence/r107-tracks-backends-2026-11-21
RUN=/workspace/molar/robot_lab_runtime/r107-isaac-flipper-step-20261207; DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"
export ROS_DOMAIN_ID=117 LAB_EXTENSION_RUN=$RUN; source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
until grep -q ALLDONE /workspace/molar/ros_ws/bumperbot_ws/docs/status/evidence/v7-lift-turns-2026-12-07/progress-gate.txt 2>/dev/null; do sleep 30; done
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_utils robot_lab_isaac > $RUN/build-leak.log 2>&1"
echo "build-leak exit=$?" >> "$DIR/progress-leak.txt"
source "$HERE/install/setup.bash"
step() { local name=$1; shift; flock -w 14400 "$LOCK" timeout --signal=INT 2400 "$@" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress-leak.txt"; }
step leak-auto-1 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/leak-auto-1" auto
step leak-auto-2 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/leak-auto-2" auto
step leak-auto-3 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/leak-auto-3" auto
step leak-fixed bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/leak-fixed" fixed
step leak-flight bash "$P/course_case.sh" isaac terrain_stairs_flight -7.3 -4.0 0.0 "$RUN/leak-flight" 100
step leak-over bash "$P/course_case.sh" isaac terrain_stairs_over -7.3 -4.0 0.0 "$RUN/leak-over" 180 6.0
step leak-probe python3 "$P/track_probe.py" isaac "$RUN/leak-probe"
step leak-nav1 python3 "$P/tracked_nav_probe.py" isaac nav_obstacle -3 -4
for c in leak-auto-1 leak-auto-2 leak-auto-3 leak-fixed; do python3 "$P/stairs_crossing.py" "$RUN/$c" >> "$DIR/progress-leak.txt" 2>&1; done
echo ALLDONE >> "$DIR/progress-leak.txt"
