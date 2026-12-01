#!/bin/bash
# V7: fleet reset during a running fleet Nav2 workload through the coordinator: fleet_demo (alpha Bumperbot, beta labbot) and four Bumperbots, Gazebo nav_empty.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v7-fleet-reset-during-mission-20261201
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"
source "$HERE/scripts/ssd_env.sh" >/dev/null; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
LOCK="$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock"
for case in ${CASES:-fleet_1 fleet_2 fleet_3 fleet4_1 fleet4_2 fleet4_3 fleet4_late1 fleet4_mid1 fleet4_mid2 fleet6_mid1 fleet6_mid2 fleet8_mid1 fleet8s_mid1 fleet8s_mid2 fleet8s_r150_1 fleet8s_r150_2}; do
  out="$RUN/$case"; spec=${case%_*}; export RESET_AFTER_S=20
  case $case in *_late*) spec=${case%_late*}; RESET_AFTER_S=90;; *_mid*) spec=${case%_mid*}; RESET_AFTER_S=50;;
    *_r[0-9]*) spec=${case%%_r[0-9]*}; RESET_AFTER_S=${case##*_r}; RESET_AFTER_S=${RESET_AFTER_S%%_*};; esac
  [ -s "$out.report.json" ] || flock -w 1800 "$LOCK" timeout --signal=INT 1500 python3 "$DIR/reset_probe.py" \
    --spec "$DIR/$spec.json" --output "$out" --report "$out.report.json" > "$out.stdout" 2> "$out.stderr"
  echo "$case exit=$? $(tail -1 "$out.stdout" 2>/dev/null | cut -c1-200)" >> "$DIR/progress.txt"; sleep 3
done
echo ALLDONE >> "$DIR/progress.txt"
