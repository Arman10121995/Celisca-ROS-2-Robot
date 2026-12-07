#!/bin/bash
# V6/I6: TIAGo fetch on Isaac with the November 20 symmetric jaw coupling (isaac_symmetric_grip): mobile_fetch_lab,
# display mode, fetch_block to drop_table with the base/arm interlock probe, as the November 17-18 Isaac attempts.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v6-isaac-tiago-fetch-20261208
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for i in ${RUNS:-1 2}; do
  flock -w 14400 "$LOCK" timeout --signal=INT 1800 python3 "$HERE/scripts/run_with_launch.py" --log "$RUN/run-$i-launch.log" \
    --launch "robot_model:=asset_pal_tiago simulator:=isaac mode:=display map_name:=mobile_fetch_lab" -- \
    python3 "$HERE/scripts/arm_pick_place_check.py" --robot asset_pal_tiago --object fetch_block --support drop_table \
    --probe-interlock > "$RUN/run-$i.json" 2> "$RUN/run-$i.err"
  echo "run-$i exit=$?" >> "$DIR/progress.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/run-$i.json" > "$DIR/run-$i.json"
done
echo ALLDONE >> "$DIR/progress.txt"
