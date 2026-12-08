#!/bin/bash
# R10.7: Isaac flipper joints with a 20 rad/s PhysX maximum velocity (was the URDF 0.3 rad/s servo slew) on top of the pose-difference
# angular rate and flipper joint rates. The step with automatic flippers three times, fixed flippers,
# the five-step flight and up-and-over, then the flat probe and a Nav2 goal as regression checks.
HERE=/workspace/molar/ros_ws/bumperbot_ws; P=$HERE/docs/status/evidence/r107-tracks-backends-2026-11-21
RUN=/workspace/molar/robot_lab_runtime/r107-isaac-flipper-step-20261207; DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"
export ROS_DOMAIN_ID=117 LAB_EXTENSION_RUN=$RUN; source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
:
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_isaac > $RUN/build-vmax.log 2>&1"
echo "build-vmax exit=$?" >> "$DIR/progress-vmax.txt"
source "$HERE/install/setup.bash"
step() { local name=$1; shift; flock -w 14400 "$LOCK" timeout --signal=INT 2400 "$@" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress-vmax.txt"; }
step vmax-auto-1 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/vmax-auto-1" auto
step vmax-auto-2 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/vmax-auto-2" auto
step vmax-auto-3 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/vmax-auto-3" auto
step vmax-fixed bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/vmax-fixed" fixed
step vmax-flight bash "$P/course_case.sh" isaac terrain_stairs_flight -7.3 -4.0 0.0 "$RUN/vmax-flight" 100
step vmax-over bash "$P/course_case.sh" isaac terrain_stairs_over -7.3 -4.0 0.0 "$RUN/vmax-over" 180 6.0
step vmax-probe python3 "$P/track_probe.py" isaac "$RUN/vmax-probe"
step vmax-nav1 python3 "$P/tracked_nav_probe.py" isaac nav_obstacle -3 -4
for c in vmax-auto-1 vmax-auto-2 vmax-auto-3 vmax-fixed; do python3 "$P/stairs_crossing.py" "$RUN/$c" >> "$DIR/progress-vmax.txt" 2>&1; done
echo ALLDONE >> "$DIR/progress-vmax.txt"
