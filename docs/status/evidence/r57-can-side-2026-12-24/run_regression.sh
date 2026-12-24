#!/bin/bash
# The Panda on its other pick-and-place maps after the finger coupling (Gazebo) and
# grasp contacts (MuJoCo) changed. Arguments: <simulator>:<map suffix>:<object> ...
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-can-side-20261224/regression
for c in "$@"; do
  IFS=: read -r sim map object <<< "$c"; n=$sim-$map
  mkdir -p $W/$n
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 900 \
    python3 scripts/run_with_launch.py --log $W/$n/launch.log --launch \
    "robot_model:=asset_franka_panda_panda simulator:=$sim mode:=display map_name:=arm_pick_place_$map allow_experimental_assets:=true" \
    -- python3 scripts/arm_pick_place_check.py --robot asset_franka_panda_panda --object $object --support place_table \
    --ready-timeout 400 --task-timeout 300 \
    > $D/regression/$n.json 2> $W/$n/check.err < /dev/null
  echo "regression $n exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done
echo ALLDONE >> $D/progress.txt
