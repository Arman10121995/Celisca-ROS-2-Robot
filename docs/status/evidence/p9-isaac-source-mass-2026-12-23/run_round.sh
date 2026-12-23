#!/bin/bash
# P9 on Isaac: drive, gait and arm checks with PhysX's own masses (before) and the source masses (after).
# Usage: run_round.sh <round name> [robot ...]
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/p9-isaac-mass-20261223/${1:-round1}; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117; shift
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
TRAINED=/workspace/molar/robot_lab_runtime/training
cell() { local name=$1 which=$2; shift 2
  local path=$PYTHONPATH; [ "$which" = before ] && path=$DIR/invented_mass:$PYTHONPATH
  PYTHONPATH=$path flock -w 14400 "$LOCK" timeout --signal=INT --kill-after=60 1500 "$@" > "$RUN/$name-$which.txt" 2>&1
  echo "$name-$which exit=$?" >> "$RUN/progress.txt"; sleep 5
}
drive() { local robot=$1 which=$2; shift 2
  cell "$robot" "$which" "$HERE/scripts/sim_drive_check.sh" isaac "$robot" nav_empty "$RUN/$robot-$which.json" "$@"
}
walk() { local robot=$1 which=$2; shift 2
  cell "$robot" "$which" python3 "$HERE/scripts/legged_motion_screen.py" --robot "$robot" --simulator isaac \
    --output "$RUN/$robot-walk-$which" "$@"
}
arm() { cell "$1" "$2" python3 "$HERE/scripts/run_with_launch.py" --log "$RUN/$1-$2.launch.log" \
  --launch "simulator:=isaac robot_model:=$1 mode:=display map_name:=nav_empty gui:=false start_rviz:=false" \
  -- python3 "$HERE/scripts/screen_urdf_arm.py"
}
robots=${*:-oomwoo ackermann_car rear_steer_car anti_ackermann_car unitree_a1 unitree_go2 unitree_b2 unitree_go2w asset_anymal asset_kinova}
for which in before after; do for robot in $robots; do
  case $robot in
    unitree_a1|unitree_go2) walk $robot $which ;;
    unitree_b2) walk $robot $which --forward 0.5 ;;
    unitree_go2w) MODE=loc drive $robot $which legged_policy:=go2w_robot_lab ;;
    asset_anymal) MODE=loc CHECK_ARGS=--strafe drive $robot $which allow_experimental_assets:=true legged_policy:=$TRAINED/anymal_walk_r2/policy ;;
    asset_kinova) arm $robot $which ;;
    *) drive $robot $which ;;
  esac
done; done
echo ALLDONE >> "$RUN/progress.txt"
