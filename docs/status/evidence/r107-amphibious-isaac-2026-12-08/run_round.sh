#!/bin/bash
# R10.7: the amphibious rover's shore round trip (bank -> water -> bank, the October 30 protocol) on Isaac, three runs,
# then MuJoCo once as a regression check of the shared launch branch. Waits for the V9 walker repeats, applies the
# launch/profile edits and builds under the lock. Wall budget 1500 s per Isaac run (500 Hz physics on the CPU solver).
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/r107-amphibious-isaac-20261208
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
until grep -q ALLDONE "$HERE/docs/status/evidence/v9-actor-push-repeats-2026-12-08/progress.txt" 2>/dev/null; do sleep 30; done
flock -w 14400 "$LOCK" bash -c "cd $HERE && { grep -q \"elif backend=='isaac'\" src/robot_lab_bringup/launch/marine_simulator.launch.py || python3 $DIR/apply_launch_edits.py; } && colcon build --packages-select robot_lab_isaac robot_lab_bringup robot_lab_robots" > "$RUN/build.log" 2>&1
echo "build exit=$?" >> "$DIR/progress.txt"; source "$HERE/install/setup.bash"
for i in ${RUNS:-1 2 3}; do
  flock -w 14400 "$LOCK" timeout --signal=INT 2400 python3 "$DIR/run_shore_roundtrip.py" isaac "$RUN/isaac-$i" 1500 900 > "$RUN/isaac-$i.txt" 2>&1
  echo "isaac-$i exit=$?" >> "$DIR/progress.txt"
  [ "$i" = 1 ] && ! grep -q '"state": "task_process_completed"\|measured_goals_reached' "$RUN/isaac-1.txt" && grep -q '"error"' "$RUN/isaac-1.txt" && break
done
flock -w 14400 "$LOCK" timeout --signal=INT 1200 python3 "$DIR/run_shore_roundtrip.py" mujoco "$RUN/mujoco-1" > "$RUN/mujoco-1.txt" 2>&1
echo "mujoco-1 exit=$?" >> "$DIR/progress.txt"
echo ALLDONE >> "$DIR/progress.txt"
