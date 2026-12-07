#!/bin/bash
# V6: parked TIAGo base drift on Isaac (arm at home, no commands, 120 s), then on MuJoCo as the reference.
# Waits for the V7 gate3 lift round.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v6-isaac-tiago-fetch-20261208
DIR=$(cd "$(dirname "$0")" && pwd); export ROS_DOMAIN_ID=117
until grep -q ALLDONE "$HERE/docs/status/evidence/v7-lift-turns-2026-12-07/progress-gate3.txt" 2>/dev/null; do sleep 30; done
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for sim in isaac mujoco; do
  flock -w 14400 "$LOCK" timeout --signal=INT 900 python3 "$HERE/scripts/run_with_launch.py" --log "$RUN/parked-$sim-launch.log" \
    --warmup 40 --launch "robot_model:=asset_pal_tiago simulator:=$sim mode:=display map_name:=mobile_fetch_lab" -- \
    python3 "$DIR/parked_base_probe.py" 120 > "$RUN/parked-$sim.json" 2> "$RUN/parked-$sim.err"
  echo "parked-$sim exit=$?" >> "$DIR/progress-parked.txt"
  cp "$RUN/parked-$sim.json" "$DIR/parked-$sim.json"
done
echo ALLDONE >> "$DIR/progress-parked.txt"
