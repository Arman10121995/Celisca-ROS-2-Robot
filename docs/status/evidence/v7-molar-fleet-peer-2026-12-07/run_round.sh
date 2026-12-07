#!/bin/bash
DIR=$(cd "$(dirname "$0")" && pwd); LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for name in ${NAMES:-peer-1 peer-2}; do
  flock -w 14400 "$LOCK" bash "$DIR/run_case.sh" "$name" > /workspace/molar/robot_lab_runtime/v7-molar-fleet-peer-20261207/$name.txt 2>&1
  echo "$name exit=$?" >> "$DIR/progress.txt"; sleep 5
done
echo ALLDONE >> "$DIR/progress.txt"
