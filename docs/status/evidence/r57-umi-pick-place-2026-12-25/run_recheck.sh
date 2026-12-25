#!/bin/bash
# What else the new settings and the plugin change reach: the UMI arm transport (R5.8) and the Panda's cube on Gazebo.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-umi-20261225/recheck; OUT=$D/results/recheck; mkdir -p $W $OUT
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
DESC=$(ls -t /workspace/molar/robot_lab_runtime/external_assets/models/asset_umi_fer/*/robot.urdf | head -1)
for s in pybullet isaac; do
  flock -w 28800 $LOCK timeout --signal=INT 1200 python3 scripts/run_with_launch.py --log $W/transport-$s.log --warmup 30 \
    --launch "robot_model:=asset_umi_fer simulator:=$s mode:=display map_name:=umi_fer_transport" -- \
    python3 scripts/hand_transport_cycle.py umi_bench --simulator $s --description "$DESC" \
    > $OUT/transport-$s.json 2> $W/transport-$s.err < /dev/null
  echo "recheck transport-$s exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done
flock -w 28800 $LOCK timeout --signal=INT 3000 python3 scripts/run_with_launch.py --log $W/panda-gazebo.log --launch \
  "robot_model:=asset_franka_panda_panda simulator:=gazebo mode:=display map_name:=arm_pick_place_lab allow_experimental_assets:=true" \
  -- python3 scripts/arm_pick_place_repeat.py --object pickup_cube --seed 1 --spread 0.08 --ready-timeout 400 --task-timeout 300 \
  > $OUT/panda-gazebo.json 2> $W/panda-gazebo.err < /dev/null
echo "recheck panda-gazebo exit=$? $(date -Is)" >> $D/progress.txt
echo ALLDONE >> $D/progress.txt
