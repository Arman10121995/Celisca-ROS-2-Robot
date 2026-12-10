#!/bin/bash
# V6: the TIAGo caster friction on Isaac (isaac_source_friction_override). For each value: re-provision TIAGo with
# ROBOT_LAB_TIAGO_CASTER_FRICTION_SWEEP, then the parked-base probe (120 s, no command) and the 2026-11-14 drive check
# replaced by base_drive_probe.py (forward 0.1 m/s 6 s, turn 0.3 rad/s 6 s): the 2026-11-14 probe's joint commands no
# longer reach today's articulation interface (control 0.01 failed with every joint at its start). 0.01 is the source value.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v6-tiago-caster-20261209; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_isaac && source install/setup.bash && python3 -m pytest -q src/robot_lab_bringup/test/test_tiago_source.py" > "$RUN/build-tests.log" 2>&1
echo "build-tests exit=$?" >> "$DIR/progress.txt"
source "$HERE/install/setup.bash"
for mu in ${VALUES:-0.01 0.05 0.1 0.2}; do
  flock -w 14400 "$LOCK" env ROBOT_LAB_TIAGO_CASTER_FRICTION_SWEEP=$mu python3 "$HERE/scripts/provision_tiago.py" > "$RUN/provision-$mu.log" 2>&1
  echo "provision-$mu exit=$?" >> "$DIR/progress.txt"
  flock -w 14400 "$LOCK" timeout --signal=INT 900 python3 "$HERE/scripts/run_with_launch.py" --log "$RUN/parked-$mu-launch.log" \
    --warmup 40 --launch "robot_model:=asset_pal_tiago simulator:=isaac mode:=display map_name:=mobile_fetch_lab" -- \
    python3 "$DIR/parked_base_probe.py" 120 > "$RUN/parked-$mu.json" 2> "$RUN/parked-$mu.err"
  echo "parked-$mu exit=$?" >> "$DIR/progress.txt"
  flock -w 14400 "$LOCK" timeout --signal=INT 900 python3 "$HERE/scripts/run_with_launch.py" --log "$RUN/drive-$mu-launch.log" \
    --warmup 40 --launch "robot_model:=asset_pal_tiago simulator:=isaac mode:=display map_name:=mobile_fetch_lab" -- \
    python3 "$DIR/base_drive_probe.py" > "$RUN/drive-$mu.json" 2> "$RUN/drive-$mu.err"
  echo "drive-$mu exit=$?" >> "$DIR/progress.txt"
done
echo "sweep ALLDONE" >> "$DIR/progress.txt"
