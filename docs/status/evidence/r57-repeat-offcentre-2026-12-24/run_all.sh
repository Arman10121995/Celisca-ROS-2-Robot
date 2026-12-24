#!/bin/bash
# Ten seeded moves per <object>-<simulator>, one receipt per round.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-repeat-20261224
for c in "$@"; do
  mkdir -p $W/$c
  case $c in
    cube-*) MAP=arm_pick_place_lab; O=pickup_cube; SPREAD=0.08;;
    offset-*) MAP=arm_pick_place_offset; O=pickup_offset; SPREAD=0.05;;
  esac
  SIM=${c#*-}; SIM=${SIM%%-*}
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 3000 \
    python3 scripts/run_with_launch.py --log $W/$c/launch.log --launch \
    "robot_model:=asset_franka_panda_panda simulator:=$SIM mode:=display map_name:=$MAP allow_experimental_assets:=true" \
    -- python3 scripts/arm_pick_place_repeat.py --object $O --seed 1 --spread $SPREAD --ready-timeout 400 --task-timeout 300 \
    > $D/results/$c.json 2> $W/$c/check.err < /dev/null
  echo "$c exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done
echo ALLDONE >> $D/progress.txt
