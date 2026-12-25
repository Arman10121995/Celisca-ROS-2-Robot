#!/bin/bash
# The coupled-finger plugin and the grip torsion changed: repeat the ten Gazebo cube moves of the arms that use them.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-yumi-20261224/recheck; mkdir -p $D/results/recheck
S=${SEED:-1}; T=; [ "$S" = 1 ] || T=-seed$S
for r in "$@"; do
  mkdir -p $W/$r
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 3000 \
    python3 scripts/run_with_launch.py --log $W/$r/launch.log --launch \
    "robot_model:=$r simulator:=gazebo mode:=display map_name:=arm_pick_place_lab allow_experimental_assets:=true" \
    -- python3 scripts/arm_pick_place_repeat.py --object pickup_cube --seed $S --spread 0.08 --robot $r \
    --ready-timeout 400 --task-timeout 300 > $D/results/recheck/$r-gazebo$T.json 2> $W/$r/check.err < /dev/null
  echo "recheck $r gazebo seed=$S exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done
echo ALLDONE >> $D/progress.txt
