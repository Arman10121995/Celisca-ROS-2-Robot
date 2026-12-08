#!/bin/bash
# R10.7 flipper servo bench: lab_tracked_strong_flippers standing on the flat start of terrain_stairs, on Isaac and MuJoCo.
# Waits for the parked TIAGo probe (the last queued round). Builds robot_lab_utils/robot_lab_isaac first (the source
# no longer has the removed traction leak).
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd); STAIRS=$HERE/docs/status/evidence/flipper-stairs-2026-11-14
RUN=/workspace/molar/robot_lab_runtime/r107-flipper-servo-bench-20261208; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
until grep -q ALLDONE "$HERE/docs/status/evidence/v6-isaac-tiago-fetch-2026-12-08/progress-parked.txt" 2>/dev/null; do sleep 30; done
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_utils robot_lab_isaac" > "$RUN/build.log" 2>&1
echo "build exit=$?" >> "$DIR/progress.txt"; source "$HERE/install/setup.bash"
for sim in isaac mujoco; do
  OUT=$RUN/$sim; mkdir -p "$OUT"
  flock -w 14400 "$LOCK" bash -c "
    PID=\$(python3 $STAIRS/launch_tracked.py $OUT/launch.log simulator:=$sim robot_model:=lab_tracked_strong_flippers map_name:=terrain_stairs spawn_x:=-6.65 spawn_y:=-5.9 spawn_yaw:=1.5708)
    CASE_OUTPUT=$OUT timeout 1200 python3 $DIR/flipper_bench.py > $OUT/probe.log 2>&1; code=\$?
    kill -INT -- -\$PID 2>/dev/null; for i in \$(seq 30); do kill -0 -- -\$PID 2>/dev/null || break; sleep 1; done; kill -KILL -- -\$PID 2>/dev/null
    exit \$code"
  echo "$sim exit=$?" >> "$DIR/progress.txt"
  cp "$OUT/result.json" "$DIR/$sim-result.json" 2>/dev/null
  grep -o "Isaac runtime: Tracks:.*" "$OUT/launch.log" 2>/dev/null | sed 's/^Isaac runtime: //' > "$DIR/$sim-track-log.txt"
done
echo ALLDONE >> "$DIR/progress.txt"
