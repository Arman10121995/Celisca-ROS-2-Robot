#!/bin/bash
# V6: the parked TIAGo probe on Isaac with the runtime's parked-wheel log (applied wheel velocity targets, rates and
# efforts every 2 s while the base command is zero and a wheel turns). Rebuilds robot_lab_isaac first.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v6-isaac-tiago-fetch-20261208
DIR=$(cd "$(dirname "$0")" && pwd); export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_isaac" > "$RUN/build-parked3.log" 2>&1
echo "build-parked3 exit=$?" >> "$DIR/progress-parked.txt"; source "$HERE/install/setup.bash"
flock -w 14400 "$LOCK" timeout --signal=INT 900 python3 "$HERE/scripts/run_with_launch.py" --log "$RUN/parked3-isaac-launch.log" \
  --warmup 40 --launch "robot_model:=asset_pal_tiago simulator:=isaac mode:=display map_name:=mobile_fetch_lab" -- \
  python3 "$DIR/parked_base_probe.py" 120 > "$RUN/parked3-isaac.json" 2> "$RUN/parked3-isaac.err"
echo "parked3-isaac exit=$?" >> "$DIR/progress-parked.txt"; cp "$RUN/parked3-isaac.json" "$DIR/parked3-isaac.json"
grep -o "Parked wheels.*\|Parked wheel log failed.*" "$RUN/parked3-isaac-launch.log" > "$DIR/parked3-wheel-log.txt"
echo ALLDONE3 >> "$DIR/progress-parked.txt"
