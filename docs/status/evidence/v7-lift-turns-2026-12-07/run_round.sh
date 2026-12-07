#!/bin/bash
# V7: two robots taking the lift in turn, three runs.
DIR=$(cd "$(dirname "$0")" && pwd); LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for name in ${NAMES:-turns-1 turns-2 turns-3}; do
  flock -w 14400 "$LOCK" bash "$DIR/run_case.sh" "$name" > /workspace/molar/robot_lab_runtime/v7-lift-turns-20261207/$name.txt 2>&1
  echo "$name exit=$?" >> "$DIR/progress.txt"; sleep 5
done
echo ALLDONE >> "$DIR/progress.txt"
