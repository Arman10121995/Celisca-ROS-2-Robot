#!/bin/bash
# V7: the lift turns again with the fleet landing gate (robot_lab_utils/fleet_landing_gate.py: one robot at a time in
# the car and the landing zones), three runs, then MOLAR's single-robot Open-RMF round trip as a regression check.
DIR=$(cd "$(dirname "$0")" && pwd); LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
RUN=/workspace/molar/robot_lab_runtime/v7-lift-turns-20261207
for name in ${NAMES:-gate-1 gate-2 gate-3}; do
  flock -w 14400 "$LOCK" bash "$DIR/run_case.sh" "$name" > $RUN/$name.txt 2>&1
  echo "$name exit=$?" >> "$DIR/progress-gate.txt"; sleep 5
done
flock -w 14400 "$LOCK" bash /workspace/molar/ros_ws/bumperbot_ws/docs/status/evidence/v7-rmf-lift-2026-12-07/run_case.sh solo-gate > $RUN/solo-gate.txt 2>&1
echo "solo-gate exit=$?" >> "$DIR/progress-gate.txt"
echo ALLDONE >> "$DIR/progress-gate.txt"
