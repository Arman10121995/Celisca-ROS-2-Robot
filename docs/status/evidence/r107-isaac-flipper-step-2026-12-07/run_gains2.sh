#!/bin/bash
# R10.7: Isaac track law with the angular rate from the pose change (not PhysX's jittery reported rate). The step with
# automatic flippers with the flipper gains set through the articulation controller (second try: full gain arrays) (kp, kd per radian; effort cap), logged before and after; then the fixed case and the flat probe.
HERE=/workspace/molar/ros_ws/bumperbot_ws; P=$HERE/docs/status/evidence/r107-tracks-backends-2026-11-21
RUN=/workspace/molar/robot_lab_runtime/r107-isaac-flipper-step-20261207; DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"
export ROS_DOMAIN_ID=117 LAB_EXTENSION_RUN=$RUN; source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_isaac > $RUN/build-gains2.log 2>&1"
echo "build-gains2 exit=$?" >> "$DIR/progress-gains2.txt"
source "$HERE/install/setup.bash"
step() { local name=$1; shift; flock -w 14400 "$LOCK" timeout --signal=INT 2400 "$@" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress-gains2.txt"; }
step gains2-auto-1 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/gains2-auto-1" auto
step gains2-auto-2 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/gains2-auto-2" auto
step gains2-fixed bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/gains2-fixed" fixed
step gains2-flight bash "$P/course_case.sh" isaac terrain_stairs_flight -7.3 -4.0 0.0 "$RUN/gains2-flight" 100
for c in gains2-auto-1 gains2-auto-2 gains2-fixed; do python3 "$P/stairs_crossing.py" "$RUN/$c" >> "$DIR/progress-gains2.txt" 2>&1; done
echo ALLDONE >> "$DIR/progress-gains2.txt"
