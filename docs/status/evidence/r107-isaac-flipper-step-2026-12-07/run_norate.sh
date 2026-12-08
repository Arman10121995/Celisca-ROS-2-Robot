#!/bin/bash
# R10.7 experiment: fix 3 (20 rad/s flipper joint bound) WITHOUT fix 2 (the flipper joint-rate term in the contact
# velocities): does the term cause the yaw kick at each riser? The source is edited only for the build and restored
# at once; the install is rebuilt from the committed source at the end. Auto step x2, flight, up-and-over.
HERE=/workspace/molar/ros_ws/bumperbot_ws; P=$HERE/docs/status/evidence/r107-tracks-backends-2026-11-21
RUN=/workspace/molar/robot_lab_runtime/r107-isaac-flipper-step-20261207; DIR=$(cd "$(dirname "$0")" && pwd)
export ROS_DOMAIN_ID=117 LAB_EXTENSION_RUN=$RUN; source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
F=src/robot_lab_isaac/python/robot_lab_isaac/isaac_runtime.py
flock -w 14400 "$LOCK" bash -c "cd $HERE && python3 - <<'PY'
p='$F'; s=open(p).read()
old='    state = dict(previous=None, report=dict(contacts=0, normal_N=0.0))\n'
assert s.count(old) == 1
open(p, 'w').write(s.replace(old, '    flipper_links = {}     # EXPERIMENT run_norate.sh: no flipper joint-rate term\n' + old, 1))
PY
colcon build --packages-select robot_lab_isaac; git checkout -- $F" > $RUN/build-norate.log 2>&1
echo "build-norate exit=$?" >> "$DIR/progress-norate.txt"
source "$HERE/install/setup.bash"
step() { local name=$1; shift; flock -w 14400 "$LOCK" timeout --signal=INT 2400 "$@" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress-norate.txt"; }
step norate-auto-1 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/norate-auto-1" auto
step norate-auto-2 bash "$P/stairs_case.sh" isaac lab_tracked_strong_flippers "$RUN/norate-auto-2" auto
step norate-flight bash "$P/course_case.sh" isaac terrain_stairs_flight -7.3 -4.0 0.0 "$RUN/norate-flight" 100
step norate-over bash "$P/course_case.sh" isaac terrain_stairs_over -7.3 -4.0 0.0 "$RUN/norate-over" 180 6.0
for c in norate-auto-1 norate-auto-2; do python3 "$P/stairs_crossing.py" "$RUN/$c" >> "$DIR/progress-norate.txt" 2>&1; done
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_isaac" > $RUN/build-restore.log 2>&1
echo "build-restore exit=$?" >> "$DIR/progress-norate.txt"
echo ALLDONE >> "$DIR/progress-norate.txt"
