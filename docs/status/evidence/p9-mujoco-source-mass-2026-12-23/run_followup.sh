#!/bin/bash
# P9 on MuJoCo, after round1: Husky with its source tyre friction, ANYmal launched as an experimental asset (round1
# refused it), and repeats of the legged cells near a limit.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/p9-mujoco-mass-20261223/followup; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
R2=/workspace/molar/robot_lab_runtime/training/anymal_walk_r2/policy
cell() { local name=$1 which=$2; shift 2
  local path=$PYTHONPATH; [ "$which" = before ] && path=$DIR/inferred_mass:$PYTHONPATH
  PYTHONPATH=$path flock -w 14400 "$LOCK" timeout --signal=INT --kill-after=60 1800 "$@" > "$RUN/$name-$which.txt" 2>&1
  echo "$name-$which exit=$?" >> "$RUN/progress.txt"
}
walk() { cell "$1-walk-$3" "$2" python3 "$HERE/scripts/legged_motion_screen.py" --robot "$1" --simulator mujoco \
    --output "$RUN/$1-walk-$3-$2" "${@:4}"; }
for i in 1 2 3; do
  cell asset_husky-$i after "$HERE/scripts/sim_drive_check.sh" mujoco asset_husky nav_empty "$RUN/asset_husky-$i-after.json"
done
CHECK_ARGS="--robot-radius 0.6" cell asset_husky-nav after "$HERE/scripts/sim_nav_mission.sh" mujoco asset_husky nav_obstacle \
  "$RUN/asset_husky-nav-after.json" allow_experimental_assets:=true
for i in 1 2; do for which in before after; do
  MODE=loc CHECK_ARGS="--strafe" cell asset_anymal-$i $which "$HERE/scripts/sim_drive_check.sh" mujoco asset_anymal nav_empty \
    "$RUN/asset_anymal-$i-$which.json" allow_experimental_assets:=true legged_policy:=$R2
  walk unitree_a1 $which $i; walk unitree_go2 $which $i
done; done
walk unitree_b2 after 1 --forward 0.5
echo ALLDONE >> "$RUN/progress.txt"
