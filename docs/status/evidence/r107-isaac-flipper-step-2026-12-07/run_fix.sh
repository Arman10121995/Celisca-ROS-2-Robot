#!/bin/bash
# R10.7: Isaac track law with the angular rate from the pose change (not PhysX's jittery reported rate). The step with
# fixed and automatic flippers (strong variant), then the flat probe and a Nav2 goal as regression checks.
HERE=/workspace/molar/ros_ws/bumperbot_ws; P=$HERE/docs/status/evidence/r107-tracks-backends-2026-11-21
RUN=/workspace/molar/robot_lab_runtime/r107-isaac-flipper-step-20261207; DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"
export ROS_DOMAIN_ID=117 LAB_EXTENSION_RUN=$RUN; source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_isaac > $RUN/build-fix.log 2>&1"
echo "build-fix exit=$?" >> "$DIR/progress-fix.txt"
source "$HERE/install/setup.bash"
step() { local name=$1; shift; flock -w 14400 "$LOCK" timeout --signal=INT 2400 "$@" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress-fix.txt"; }
step fix-fixed bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/fix-fixed" fixed
step fix-auto-1 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/fix-auto-1" auto
step fix-auto-2 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/fix-auto-2" auto
step fix-probe python3 "$P/track_probe.py" isaac "$RUN/fix-probe"
step fix-nav1 python3 "$P/tracked_nav_probe.py" isaac nav_obstacle -3 -4
for c in fix-fixed fix-auto-1 fix-auto-2; do python3 "$P/stairs_crossing.py" "$RUN/$c" >> "$DIR/progress-fix.txt" 2>&1; done
echo ALLDONE >> "$DIR/progress-fix.txt"
