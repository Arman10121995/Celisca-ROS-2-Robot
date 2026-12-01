#!/bin/bash
# V10: the October 13 R7.3 live scan replays (Gazebo and MuJoCo nav_maze bags) repeated at the current revision:
# plain, biased odometry and wrong-pose recovery, with October's commands. One lock hold for the whole round.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
source "$HERE/scripts/ssd_env.sh" >/dev/null; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
LOCK="$ROBOT_LAB_RUNTIME_ROOT/physics-qualification.lock"; BAGS=$ROBOT_LAB_RUNTIME_ROOT
flock -w 3600 "$LOCK" bash -c "
for sim in gazebo mujoco; do
  bags=\$(ls -d $BAGS/claude-r73-live-\$sim/*.bag)
  python3 $HERE/scripts/r7_3_live_scan_replay.py --map nav_maze --out $DIR/\$sim \$bags > $DIR/\$sim.log 2>&1; echo \"\$sim exit=\$?\" >> $DIR/progress.txt
  python3 $HERE/scripts/r7_3_live_scan_replay.py --map nav_maze --odom-bias --out $DIR/\$sim-biased \$bags > $DIR/\$sim-biased.log 2>&1; echo \"\$sim-biased exit=\$?\" >> $DIR/progress.txt
  python3 $HERE/scripts/r7_3_recovery_replay.py --map nav_maze --out $DIR/recovery-\$sim \$bags > $DIR/recovery-\$sim.log 2>&1; echo \"recovery-\$sim exit=\$?\" >> $DIR/progress.txt
done"
echo ALLDONE >> "$DIR/progress.txt"
