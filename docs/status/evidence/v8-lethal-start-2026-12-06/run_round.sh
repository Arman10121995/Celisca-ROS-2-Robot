#!/bin/bash
# V8: the CELISCA goal-B "Starting point in lethal space" abort (2026-11-22 run 1), reproduced.
# MOLAR is spawned at that run's truth pose beside the pillar corner, AMCL starts at its
# estimate (0.09 m towards the corner, inside the 0.31 m inscribed radius), and goal B is sent
# with the mission's heading rule (along the line from goal A).
#   VARIANT  output folder (before / after the behaviour-tree change)
#   CELLS    "<sim>:<run> ..." (default gazebo:1 gazebo:2 gazebo:3)
#   POSE     "truth_x truth_y truth_yaw est_x est_y est_yaw" (default: run 1's)
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
VARIANT=${VARIANT:-before}; RUN=/workspace/molar/robot_lab_runtime/v8-lethal-start-20261206/$VARIANT
mkdir -p "$RUN" "$DIR/$VARIANT"
source "$HERE/scripts/ssd_env.sh" >/dev/null
export ROS_DOMAIN_ID=117; LOCK="$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock"; cd "$HERE"
read -r TX TY TYAW EX EY EYAW <<< "${POSE:--4.465 -2.909 1.8387 -4.509 -2.829 1.9239}"
for cell in ${CELLS:-gazebo:1 gazebo:2 gazebo:3}; do
  sim=${cell%%:*}; i=${cell##*:}; out="$RUN/$sim-$i.json"
  [ -s "$out" ] && continue
  CHECKER="$HERE/scripts/sim_nav_goals.py" TIMEOUT=600 \
  CHECK_ARGS="--base base_link --robot-radius 0.49 --start -4.475 -3.625 --goal -0.725 -1.825 --goal-timeout 300" \
    flock -w 3600 "$LOCK" timeout --signal=INT 1200 scripts/sim_nav_mission.sh "$sim" molar_hri celisca_floor_1_detailed "$out" \
      spawn_x:=$TX spawn_y:=$TY spawn_yaw:=$TYAW initial_pose_x:=$EX initial_pose_y:=$EY initial_pose_yaw:=$EYAW \
      > "$RUN/$sim-$i.log" 2>&1
  echo "$VARIANT $cell exit=$?" >> "$DIR/progress-$VARIANT.txt"
  python3 - "$out" "$DIR/$VARIANT/$sim-$i.json" <<'PY'
import json, sys
text = open(sys.argv[1]).read().replace('/workspace/molar/robot_lab_runtime/', 'robot_lab_runtime/')
open(sys.argv[2], 'w').write(text)
PY
  grep -h "lethal\|Running \|Exiting\|failed\|Goal \|Reached the goal" "$out.launch.log" \
    | grep -v "Creating\|Configuring\|Activating\|Dbg\|MESA\|libEGL\|rcl" \
    | sed 's/\[[0-9.]*\]//' | cut -c1-200 > "$DIR/$VARIANT/$sim-$i.events.txt"
done
echo "$VARIANT ALLDONE" >> "$DIR/progress-$VARIANT.txt"
