#!/bin/bash
# P9 on MuJoCo: drive and gait checks with the inferred base masses (before) and the source masses (after).
# Usage: run_round.sh <round name>
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/p9-mujoco-mass-20261223/${1:-round1}; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
TRAINED=/workspace/molar/robot_lab_runtime/training
cell() { local name=$1 which=$2; shift 2
  local path=$PYTHONPATH; [ "$which" = before ] && path=$DIR/inferred_mass:$PYTHONPATH
  PYTHONPATH=$path flock -w 14400 "$LOCK" timeout --signal=INT --kill-after=60 1500 "$@" > "$RUN/$name-$which.txt" 2>&1
  echo "$name-$which exit=$?" >> "$RUN/progress.txt"
}
drive() { local robot=$1 which=$2 args=$3; shift 3
  CHECK_ARGS="$args" cell "$robot" "$which" "$HERE/scripts/sim_drive_check.sh" mujoco "$robot" nav_empty "$RUN/$robot-$which.json" "$@"
}
walk() { local robot=$1 which=$2; shift 2
  cell "$robot-walk" "$which" python3 "$HERE/scripts/legged_motion_screen.py" --robot "$robot" --simulator mujoco \
    --output "$RUN/$robot-walk-$which" "$@"
}
for which in before after; do
  for robot in bumperbot oomwoo labbot ackermann_car rear_steer_car anti_ackermann_car four_wheel_steer_car \
               asset_turtlebot3_burger asset_turtlebot3_waffle asset_turtlebot4_standard asset_turtlebot4_lite asset_husky; do
    drive $robot $which ""
  done
  drive mecanum_car $which --strafe
  for robot in lab_tracked lab_tracked_articulated; do drive $robot $which "--cmd-topic /key_vel"; done
  walk unitree_a1 $which; walk unitree_go2 $which; walk unitree_b2 $which --forward 0.5
  MODE=loc drive unitree_go2w $which "" legged_policy:=go2w_robot_lab
  MODE=loc drive asset_anymal $which "" legged_policy:=$TRAINED/anymal_walk_r2/policy
done
echo ALLDONE >> "$RUN/progress.txt"
