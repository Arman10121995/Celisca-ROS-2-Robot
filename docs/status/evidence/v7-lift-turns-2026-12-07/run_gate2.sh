#!/bin/bash
# V7: the lift turns with the landing gate and the RMF start-vertex skip (fleet_rmf_adapter.START_SKIP_M: a route
# whose first waypoint is where the robot stands does not drive to it again), three runs, then MOLAR solo as a check.
flock -w 14400 /workspace/molar/robot_lab_runtime/physics-qualification.lock bash -c "cd /workspace/molar/ros_ws/bumperbot_ws && source scripts/ssd_env.sh >/dev/null 2>&1 && colcon build --packages-select robot_lab_utils" > /workspace/molar/robot_lab_runtime/v7-lift-turns-20261207/build-gate2.log 2>&1
DIR=$(cd "$(dirname "$0")" && pwd); LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
RUN=/workspace/molar/robot_lab_runtime/v7-lift-turns-20261207
for name in ${NAMES:-gate2-1 gate2-2 gate2-3}; do
  flock -w 14400 "$LOCK" bash "$DIR/run_case.sh" "$name" > $RUN/$name.txt 2>&1
  echo "$name exit=$?" >> "$DIR/progress-gate2.txt"; sleep 5
done
flock -w 14400 "$LOCK" bash /workspace/molar/ros_ws/bumperbot_ws/docs/status/evidence/v7-rmf-lift-2026-12-07/run_case.sh solo-gate2 > $RUN/solo-gate2.txt 2>&1
echo "solo-gate2 exit=$?" >> "$DIR/progress-gate2.txt"
echo ALLDONE >> "$DIR/progress-gate2.txt"
