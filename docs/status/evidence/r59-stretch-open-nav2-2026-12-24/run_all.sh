#!/bin/bash
# Stretch 3 fetch with Nav2 transit in the open fetch lab, beam-model AMCL.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r59-stretch-open-nav2-20261224
for case in "${@:-pybullet-1 isaac-1 pybullet-2 isaac-2 pybullet-3 isaac-3}"; do for c in $case; do
  mkdir -p $W/$c
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 1500 \
    python3 scripts/run_with_launch.py --log $W/$c/launch.log --launch \
    "robot_model:=asset_hello_stretch3 simulator:=${c%%-*} mode:=nav map_name:=mobile_fetch_lab allow_experimental_assets:=true" \
    -- python3 scripts/arm_pick_place_check.py --robot asset_hello_stretch3 --object fetch_block --support drop_table \
    --pose-source rgbd --transit nav2 --probe-interlock --probe-joint joint_head_pan --ready-timeout 400 --task-timeout 900 \
    > $D/results/$c.json 2> $W/$c/check.err < /dev/null
  echo "$c exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done; done
echo ALLDONE >> $D/progress.txt
