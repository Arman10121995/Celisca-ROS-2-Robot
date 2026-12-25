#!/bin/bash
# The Panda's off-centre part (ten moves) and its lying can (one move) on Gazebo with the final finger coupling.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-yumi-20261224/recheck; OUT=$D/results/recheck
run() {  # <name> <map> <client and arguments...>
  local n=$1 m=$2; shift 2; mkdir -p $W/$n
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 3000 \
    python3 scripts/run_with_launch.py --log $W/$n/launch.log --launch \
    "robot_model:=asset_franka_panda_panda simulator:=gazebo mode:=display map_name:=$m allow_experimental_assets:=true" \
    -- python3 "$@" --robot asset_franka_panda_panda --ready-timeout 400 --task-timeout 300 \
    > $OUT/$n.json 2> $W/$n/check.err < /dev/null
  echo "recheck $n exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
}
run panda-offset-gazebo arm_pick_place_offset scripts/arm_pick_place_repeat.py --object pickup_offset --seed 1 --spread 0.05
run panda-can-gazebo arm_pick_place_can_side scripts/arm_pick_place_check.py --object pickup_can --support place_table
echo ALLDONE >> $D/progress.txt
