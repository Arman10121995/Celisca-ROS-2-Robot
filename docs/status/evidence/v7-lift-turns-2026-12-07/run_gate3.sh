#!/bin/bash
# V7: the lift turns with the landing gate and the leading-waypoint skip (fleet_landing_gate.leading_reached: RMF's
# interpolated start and the vertex the robot stands on are not driven again), three runs, then MOLAR solo as a check.
# Waits for the V5 rounds; the focused unit tests run first under the lock.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock; RUN=/workspace/molar/robot_lab_runtime/v7-lift-turns-20261207
until grep -q ALLDONE "$HERE/docs/status/evidence/v5-reacting-people-2026-12-08/progress.txt" 2>/dev/null; do sleep 30; done
flock -w 14400 "$LOCK" bash -c "cd $HERE && source /opt/ros/humble/setup.bash && source install/setup.bash && PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q src/robot_lab_utils/test/test_fleet_landing_gate.py" > $RUN/tests-gate3.log 2>&1
echo "tests exit=$?" >> "$DIR/progress-gate3.txt"
for name in ${NAMES:-gate3-1 gate3-2 gate3-3}; do
  flock -w 14400 "$LOCK" bash "$DIR/run_case.sh" "$name" > $RUN/$name.txt 2>&1
  echo "$name exit=$?" >> "$DIR/progress-gate3.txt"; sleep 5
done
flock -w 14400 "$LOCK" bash /workspace/molar/ros_ws/bumperbot_ws/docs/status/evidence/v7-rmf-lift-2026-12-07/run_case.sh solo-gate3 > $RUN/solo-gate3.txt 2>&1
echo "solo-gate3 exit=$?" >> "$DIR/progress-gate3.txt"
echo ALLDONE >> "$DIR/progress-gate3.txt"
