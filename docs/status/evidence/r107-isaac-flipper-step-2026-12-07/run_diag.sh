#!/bin/bash
# R10.7: why the Isaac tracked vehicle keeps rearing after the tilt stop (0.6 -> 1.26 rad with a zero command; MuJoCo
# stops at 0.657). The November 21 step case with fixed flippers, with the track log every 0.5 s (net belt force,
# traction bias, twist). Rebuilds robot_lab_isaac first, under the lock.
HERE=/workspace/molar/ros_ws/bumperbot_ws; P=$HERE/docs/status/evidence/r107-tracks-backends-2026-11-21
RUN=/workspace/molar/robot_lab_runtime/r107-isaac-flipper-step-20261207; DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"
export ROS_DOMAIN_ID=117; source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_isaac > $RUN/build.log 2>&1"
echo "build exit=$?" >> "$DIR/progress.txt"
source "$HERE/install/setup.bash"
step() { local name=$1; shift; flock -w 14400 "$LOCK" "$@" > "$RUN/$name.txt" 2>&1; echo "$name exit=$?" >> "$DIR/progress.txt"; }
step ${CASE:-fixed-diag} bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/${CASE:-fixed-diag}" fixed
echo ALLDONE >> "$DIR/progress.txt"
