#!/bin/bash
# R10.7: Isaac track law with flipper contacts moving at the flipper's joint rate about its axle (as MuJoCo's per-body
# velocities), on top of the pose-difference angular rate. The step with automatic flippers twice, fixed flippers,
# the five-step flight and up-and-over, then the flat probe and a Nav2 goal as regression checks.
HERE=/workspace/molar/ros_ws/bumperbot_ws; P=$HERE/docs/status/evidence/r107-tracks-backends-2026-11-21
RUN=/workspace/molar/robot_lab_runtime/r107-isaac-flipper-step-20261207; DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"
export ROS_DOMAIN_ID=117 LAB_EXTENSION_RUN=$RUN; source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
until grep -q ALLDONE "$DIR/progress-gains2.txt" 2>/dev/null; do sleep 30; done
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_utils robot_lab_isaac > $RUN/build-rate.log 2>&1"
echo "build-rate exit=$?" >> "$DIR/progress-rate.txt"
source "$HERE/install/setup.bash"
step() { local name=$1; shift; flock -w 14400 "$LOCK" timeout --signal=INT 2400 "$@" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress-rate.txt"; }
step rate-auto-1 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/rate-auto-1" auto
step rate-auto-2 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/rate-auto-2" auto
step rate-fixed bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/rate-fixed" fixed
step rate-flight bash "$P/course_case.sh" isaac terrain_stairs_flight -7.3 -4.0 0.0 "$RUN/rate-flight" 100
step rate-over bash "$P/course_case.sh" isaac terrain_stairs_over -7.3 -4.0 0.0 "$RUN/rate-over" 180 6.0
step rate-probe python3 "$P/track_probe.py" isaac "$RUN/rate-probe"
step rate-nav1 python3 "$P/tracked_nav_probe.py" isaac nav_obstacle -3 -4
for c in rate-auto-1 rate-auto-2 rate-fixed; do python3 "$P/stairs_crossing.py" "$RUN/$c" >> "$DIR/progress-rate.txt" 2>&1; done
echo ALLDONE >> "$DIR/progress-rate.txt"
