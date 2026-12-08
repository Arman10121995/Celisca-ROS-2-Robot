#!/bin/bash
# V6: TIAGo on Isaac with the capped wheel damping (cap / 0.05 rad/s instead of 5.7e5 Nm s/rad): the parked probe twice,
# then the fetch twice (as run_round.sh). Rebuilds robot_lab_isaac first.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v6-isaac-tiago-fetch-20261208
DIR=$(cd "$(dirname "$0")" && pwd); export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_isaac" > "$RUN/build-damping.log" 2>&1
echo "build-damping exit=$?" >> "$DIR/progress-damping.txt"; source "$HERE/install/setup.bash"
for i in 1 2; do
  flock -w 14400 "$LOCK" timeout --signal=INT 900 python3 "$HERE/scripts/run_with_launch.py" --log "$RUN/damped-parked-$i-launch.log" \
    --warmup 40 --launch "robot_model:=asset_pal_tiago simulator:=isaac mode:=display map_name:=mobile_fetch_lab" -- \
    python3 "$DIR/parked_base_probe.py" 120 > "$RUN/damped-parked-$i.json" 2> "$RUN/damped-parked-$i.err"
  echo "damped-parked-$i exit=$?" >> "$DIR/progress-damping.txt"; cp "$RUN/damped-parked-$i.json" "$DIR/"
done
for i in 1 2; do
  flock -w 14400 "$LOCK" timeout --signal=INT 1800 python3 "$HERE/scripts/run_with_launch.py" --log "$RUN/damped-fetch-$i-launch.log" \
    --launch "robot_model:=asset_pal_tiago simulator:=isaac mode:=display map_name:=mobile_fetch_lab" -- \
    python3 "$HERE/scripts/arm_pick_place_check.py" --robot asset_pal_tiago --object fetch_block --support drop_table \
    --probe-interlock > "$RUN/damped-fetch-$i.json" 2> "$RUN/damped-fetch-$i.err"
  echo "damped-fetch-$i exit=$?" >> "$DIR/progress-damping.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/damped-fetch-$i.json" > "$DIR/damped-fetch-$i.json"
done
grep -h -o "Capped wheel damping.*" "$RUN/damped-parked-1-launch.log" >> "$DIR/progress-damping.txt"
echo ALLDONE >> "$DIR/progress-damping.txt"
