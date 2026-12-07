#!/bin/bash
# R10.7: Isaac track law with the angular rate from the pose change (not PhysX's jittery reported rate). The step with
# automatic flippers again with the flipper joint efforts in the log.
HERE=/workspace/molar/ros_ws/bumperbot_ws; P=$HERE/docs/status/evidence/r107-tracks-backends-2026-11-21
RUN=/workspace/molar/robot_lab_runtime/r107-isaac-flipper-step-20261207; DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"
export ROS_DOMAIN_ID=117 LAB_EXTENSION_RUN=$RUN; source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_isaac > $RUN/build-effort.log 2>&1"
echo "build-effort exit=$?" >> "$DIR/progress-effort.txt"
source "$HERE/install/setup.bash"
step() { local name=$1; shift; flock -w 14400 "$LOCK" timeout --signal=INT 2400 "$@" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress-effort.txt"; }
step effort-auto bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/effort-auto" auto
for c in effort-auto; do python3 "$P/stairs_crossing.py" "$RUN/$c" >> "$DIR/progress-effort.txt" 2>&1; done
echo ALLDONE >> "$DIR/progress-effort.txt"
