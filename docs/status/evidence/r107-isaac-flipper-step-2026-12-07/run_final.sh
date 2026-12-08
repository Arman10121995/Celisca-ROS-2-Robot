#!/bin/bash
# R10.7 confirmation: the final law (pose-difference angular rate, 20 rad/s flipper joint bound, no flipper joint-rate
# term): the step with automatic flippers once, fixed flippers,
# the five-step flight and up-and-over, then the flat probe and a Nav2 goal as regression checks.
HERE=/workspace/molar/ros_ws/bumperbot_ws; P=$HERE/docs/status/evidence/r107-tracks-backends-2026-11-21
RUN=/workspace/molar/robot_lab_runtime/r107-isaac-flipper-step-20261207; DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"
export ROS_DOMAIN_ID=117 LAB_EXTENSION_RUN=$RUN; source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
:
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_utils robot_lab_isaac > $RUN/build-final.log 2>&1"
echo "build-final exit=$?" >> "$DIR/progress-final.txt"
source "$HERE/install/setup.bash"
step() { local name=$1; shift; flock -w 14400 "$LOCK" timeout --signal=INT 2400 "$@" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress-final.txt"; }
step final-auto-1 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/final-auto-1" auto
step final-fixed bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/final-fixed" fixed
step final-flight bash "$P/course_case.sh" isaac terrain_stairs_flight -7.3 -4.0 0.0 "$RUN/final-flight" 100
step final-over bash "$P/course_case.sh" isaac terrain_stairs_over -7.3 -4.0 0.0 "$RUN/final-over" 180 6.0
step final-probe python3 "$P/track_probe.py" isaac "$RUN/final-probe"
step final-nav1 python3 "$P/tracked_nav_probe.py" isaac nav_obstacle -3 -4
echo ALLDONE >> "$DIR/progress-final.txt"
