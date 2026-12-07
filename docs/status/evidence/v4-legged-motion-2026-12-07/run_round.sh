#!/bin/bash
# V4: walking and turning screens (scripts/legged_motion_screen.py: forward 0.3 m/s, turn 0.5 rad/s, arc 0.25 m/s at
# 0.3 rad/s, 8 s each with stops, nav_empty, mode:=slam) for the legged policy robots on their backends.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v4-legged-motion-20261207; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
cell() { local name=$1-$2
  flock -w 14400 "$LOCK" timeout --signal=INT 900 python3 "$HERE/scripts/legged_motion_screen.py" --robot "$1" \
    --simulator "$2" --output "$RUN/$name" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/$name/report.json" > "$DIR/$name.json"
}
for sim in mujoco isaac; do cell unitree_a1 $sim; done
for sim in mujoco isaac gazebo; do cell unitree_go2 $sim; done
for sim in mujoco isaac; do cell unitree_g1_29dof $sim; done
for sim in mujoco isaac; do cell unitree_b2 $sim; done
echo ALLDONE >> "$DIR/progress.txt"
