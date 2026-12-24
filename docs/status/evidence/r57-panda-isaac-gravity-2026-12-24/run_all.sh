#!/bin/bash
# The Panda on Isaac with isaac_native_gravity_compensation, one receipt per case.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-panda-gravity-20261224
for c in "$@"; do
  mkdir -p $W/$c; R=arm_pick_place_repeat.py; S=arm_pick_place_check.py
  case $c in
    cube) MAP=arm_pick_place_lab; CHECK="$R --object pickup_cube --seed 1 --spread 0.08";;
    offset) MAP=arm_pick_place_offset; CHECK="$R --object pickup_offset --seed 1 --spread 0.05";;
    can_side) MAP=arm_pick_place_can_side; CHECK="$S --object pickup_can --support place_table";;
    mesh) MAP=arm_pick_place_compound_mesh; CHECK="$S --object pickup_stepped_mesh --support place_table";;
    arch) MAP=arm_pick_place_compound_arch; CHECK="$S --object pickup_stepped_arch --support place_table";;
  esac
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 3000 \
    python3 scripts/run_with_launch.py --log $W/$c/launch.log --launch \
    "robot_model:=asset_franka_panda_panda simulator:=isaac mode:=display map_name:=$MAP allow_experimental_assets:=true" \
    -- python3 scripts/$CHECK --robot asset_franka_panda_panda --ready-timeout 400 --task-timeout 300 \
    > $D/results/$c.json 2> $W/$c/check.err < /dev/null
  echo "$c exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done
echo ALLDONE >> $D/progress.txt
