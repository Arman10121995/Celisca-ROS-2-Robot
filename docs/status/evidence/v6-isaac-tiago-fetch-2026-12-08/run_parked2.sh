#!/bin/bash
# V6: the parked TIAGo probe again on Isaac, now with the wheel joint angles, after the flipper bench.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v6-isaac-tiago-fetch-20261208
DIR=$(cd "$(dirname "$0")" && pwd); export ROS_DOMAIN_ID=117
until grep -q ALLDONE "$HERE/docs/status/evidence/r107-flipper-servo-bench-2026-12-08/progress.txt" 2>/dev/null; do sleep 30; done
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 "$LOCK" timeout --signal=INT 900 python3 "$HERE/scripts/run_with_launch.py" --log "$RUN/parked2-isaac-launch.log" \
  --warmup 40 --launch "robot_model:=asset_pal_tiago simulator:=isaac mode:=display map_name:=mobile_fetch_lab" -- \
  python3 "$DIR/parked_base_probe.py" 120 > "$RUN/parked2-isaac.json" 2> "$RUN/parked2-isaac.err"
echo "parked2-isaac exit=$?" >> "$DIR/progress-parked.txt"; cp "$RUN/parked2-isaac.json" "$DIR/parked2-isaac.json"
echo ALLDONE2 >> "$DIR/progress-parked.txt"
