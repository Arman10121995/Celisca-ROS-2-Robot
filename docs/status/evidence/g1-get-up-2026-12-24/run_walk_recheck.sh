#!/bin/bash
# G1 walking screens on Isaac, repeated after its relative mesh names were resolved: before, Isaac ran the G1
# without the collision shapes of those meshes. Protocol of v4-legged-motion-2026-12-07 (forward 0.3 m/s, turn 0.5 rad/s, arc).
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/g1-walk-recheck-20261224; mkdir -p "$RUN" "$DIR/walk"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for i in 1 2 3; do
  name=isaac-$i
  flock -w 14400 "$LOCK" timeout --signal=INT 900 python3 "$HERE/scripts/legged_motion_screen.py" --robot unitree_g1_29dof \
    --simulator isaac --output "$RUN/$name" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/walk/progress.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/$name/report.json" > "$DIR/walk/$name.json"
done
echo ALLDONE >> "$DIR/walk/progress.txt"
