#!/bin/bash
# R10.7: the amphibious shore round trip on Isaac, three runs, after the water-world fix (visual-only models no longer
# collide). Waits for run_round.sh, archives its lid-run as second-water-lid/, rebuilds robot_lab_isaac under the lock.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/r107-amphibious-isaac-20261208
DIR=$(cd "$(dirname "$0")" && pwd); export ROS_DOMAIN_ID=117
until grep -q ALLDONE "$DIR/progress.txt" 2>/dev/null; do sleep 30; done
mkdir -p "$RUN/second-water-lid" "$DIR/second-water-lid"; mv "$RUN/isaac-1" "$RUN/isaac-1.txt" "$RUN/second-water-lid/"
cp "$RUN"/second-water-lid/isaac-1/*/extension-mission-result.json "$DIR/second-water-lid/isaac-1-result.json"
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_isaac" > "$RUN/build-isaac.log" 2>&1
echo "build-isaac exit=$?" >> "$DIR/progress-isaac.txt"; source "$HERE/install/setup.bash"
for i in ${RUNS:-1 2 3}; do
  flock -w 14400 "$LOCK" timeout --signal=INT 2400 python3 "$DIR/run_shore_roundtrip.py" isaac "$RUN/isaac-$i" 1500 900 > "$RUN/isaac-$i.txt" 2>&1
  echo "isaac-$i exit=$?" >> "$DIR/progress-isaac.txt"
  cp "$RUN"/isaac-$i/*/extension-mission-result.json "$DIR/isaac-$i-result.json" 2>/dev/null
done
echo ALLDONE >> "$DIR/progress-isaac.txt"
