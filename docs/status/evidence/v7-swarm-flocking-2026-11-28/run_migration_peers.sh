#!/bin/bash
# V7: flocking with migration only while peers are seen (heading 0, +x) after the migration term (2026-11-28), same triangle, probe and 120 s, twice.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v7-swarm-flocking-20261128/migration-peers
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"
source "$HERE/scripts/ssd_env.sh" >/dev/null; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
export ROS_DOMAIN_ID=117 SWARM_SESSION="$DIR/session-open-triangle.yaml" CASE_SWARM_EXTRA='{"migrate": true, "heading": 0.0}'
LOCK="$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock"; CASE="$HERE/docs/status/evidence/v7-swarm-aggregation-2026-11-22/run_case.py"
for name in peers-1 peers-2; do
  [ -s "$RUN/$name/agg/result.json" ] || SWARM_PHASES=local_flocking:120 flock -w 3600 "$LOCK" python3 "$CASE" "$RUN/$name"
  echo "$name exit=$?" >> "$DIR/progress-migration-peers.txt"; sleep 5
done
echo ALLDONE >> "$DIR/progress-migration-peers.txt"
