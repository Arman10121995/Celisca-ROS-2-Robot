#!/bin/bash
# The Panda's earlier Gazebo scenes with the arm servo and the grip torsion: one move each, <map suffix>:<object>.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-repeat-20261224/recheck; mkdir -p $D/results/recheck
for c in "$@"; do
  m=${c%%:*}; mkdir -p $W/$m-gazebo
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 900 \
    python3 scripts/run_with_launch.py --log $W/$m-gazebo/launch.log --launch \
    "robot_model:=asset_franka_panda_panda simulator:=gazebo mode:=display map_name:=arm_pick_place_$m allow_experimental_assets:=true" \
    -- python3 scripts/arm_pick_place_check.py --robot asset_franka_panda_panda --object ${c#*:} --support place_table \
    --ready-timeout 400 --task-timeout 300 \
    > $D/results/recheck/$m-gazebo.json 2> $W/$m-gazebo/check.err < /dev/null
  echo "recheck-$m-gazebo exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done

echo ALLDONE >> $D/progress.txt
