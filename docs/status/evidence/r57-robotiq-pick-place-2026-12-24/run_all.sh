#!/bin/bash
# Ten seeded cube moves per <robot>-<simulator>, one receipt per round.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-robotiq-20261224
for c in "$@"; do
  mkdir -p $W/$c
  case $c in
    robotiq-*) ROBOT=asset_robotiq_fer;;
    panda-*) ROBOT=asset_franka_panda_panda;;
  esac
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 3000 \
    python3 scripts/run_with_launch.py --log $W/$c/launch.log --launch \
    "robot_model:=$ROBOT simulator:=${c#*-} mode:=display map_name:=arm_pick_place_lab allow_experimental_assets:=true" \
    -- python3 scripts/arm_pick_place_repeat.py --robot $ROBOT --object pickup_cube --seed 1 --spread 0.08 --ready-timeout 400 --task-timeout 300 \
    > $D/results/$c.json 2> $W/$c/check.err < /dev/null
  echo "$c exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done
echo ALLDONE >> $D/progress.txt
