#!/bin/bash
# URDF Panda pick and place of the can lying on its side, one receipt per run.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-can-side-20261224
for c in "$@"; do
  mkdir -p $W/$c
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 900 \
    python3 scripts/run_with_launch.py --log $W/$c/launch.log --launch \
    "robot_model:=asset_franka_panda_panda simulator:=${c%%-*} mode:=display map_name:=arm_pick_place_can_side allow_experimental_assets:=true" \
    -- python3 scripts/arm_pick_place_check.py --robot asset_franka_panda_panda --object pickup_can --support place_table \
    --ready-timeout 400 --task-timeout 300 \
    > $D/results/$c.json 2> $W/$c/check.err < /dev/null
  echo "$c exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done
echo ALLDONE >> $D/progress.txt
