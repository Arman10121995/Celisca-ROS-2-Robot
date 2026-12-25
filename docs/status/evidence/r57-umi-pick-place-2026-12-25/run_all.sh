#!/bin/bash
# The FER with the UMI gripper moves the cube ten times between the tables, one receipt per simulator.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-umi-20261225/${ROUND:-1}; OUT=$D/results/${ROUND:-1}; mkdir -p $OUT
for s in "$@"; do
  mkdir -p $W/$s
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 3000 \
    python3 scripts/run_with_launch.py --log $W/$s/launch.log --launch \
    "robot_model:=asset_umi_fer simulator:=$s mode:=display map_name:=arm_pick_place_lab allow_experimental_assets:=true" \
    -- python3 scripts/arm_pick_place_repeat.py --object pickup_cube --seed ${SEED:-1} --spread 0.08 --robot asset_umi_fer \
    --ready-timeout 400 --task-timeout 300 > $OUT/$s${SEED:+-seed$SEED}.json 2> $W/$s/check.err < /dev/null
  echo "round ${ROUND:-1} $s${SEED:+ seed=$SEED} exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done
echo ALLDONE >> $D/progress.txt
