#!/bin/bash
# R10.7: the strong-flipper auto step on Isaac three times with the per-step "flipper far" log (applied drive target,
# angle, rate and effort while a flipper is over 0.5 rad from its target). Waits for the parked TIAGo wheel probe.
HERE=/workspace/molar/ros_ws/bumperbot_ws; P=$HERE/docs/status/evidence/r107-tracks-backends-2026-11-21
RUN=/workspace/molar/robot_lab_runtime/r107-isaac-flipper-step-20261207; DIR=$(cd "$(dirname "$0")" && pwd)
export ROS_DOMAIN_ID=117 LAB_EXTENSION_RUN=$RUN; source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
until grep -q ALLDONE2 "$HERE/docs/status/evidence/v6-isaac-tiago-fetch-2026-12-08/progress-parked.txt" 2>/dev/null; do sleep 30; done
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_isaac" > $RUN/build-far.log 2>&1
echo "build-far exit=$?" >> "$DIR/progress-far.txt"
source "$HERE/install/setup.bash"
for i in 1 2 3; do
  flock -w 14400 "$LOCK" timeout --signal=INT 2400 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/far-auto-$i" auto > "$RUN/far-auto-$i.txt" 2>&1
  echo "far-auto-$i exit=$?" >> "$DIR/progress-far.txt"
  python3 "$P/stairs_crossing.py" "$RUN/far-auto-$i" >> "$DIR/progress-far.txt" 2>&1
done
echo ALLDONE >> "$DIR/progress-far.txt"
