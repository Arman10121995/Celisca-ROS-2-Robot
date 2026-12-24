#!/bin/bash
# The shared pick-place node changed: one run each of robots that also use it.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-robotiq-20261224; mkdir -p $D/results/recheck
for c in "$@"; do
  mkdir -p $W/recheck-$c; sim=${c#*-}
  POSE="--pose-source rgbd"
  case $c in
    panda-*) ROBOT=asset_franka_panda_panda; L="mode:=display map_name:=arm_pick_place_lab"
      CHECK="arm_pick_place_repeat.py --object pickup_cube --seed 1 --spread 0.08 --task-timeout 300";;
    tiago-*) ROBOT=asset_pal_tiago; L="mode:=display map_name:=mobile_fetch_lab spawn_x:=-1.0 spawn_y:=-1.0"
      CHECK="arm_pick_place_check.py --object fetch_block --support drop_table $POSE --task-timeout 900";;
    stretch-*) ROBOT=asset_hello_stretch3; L="mode:=nav map_name:=mobile_fetch_lab"
      CHECK="arm_pick_place_check.py --object fetch_block --support drop_table $POSE --transit nav2 --probe-interlock --probe-joint joint_head_pan --task-timeout 900";;
  esac
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 3000 \
    python3 scripts/run_with_launch.py --log $W/recheck-$c/launch.log --launch \
    "robot_model:=$ROBOT simulator:=$sim $L allow_experimental_assets:=true" \
    -- python3 scripts/$CHECK --robot $ROBOT --ready-timeout 400 \
    > $D/results/recheck/$c.json 2> $W/recheck-$c/check.err < /dev/null
  echo "recheck $c exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done
echo ALLDONE >> $D/progress.txt
