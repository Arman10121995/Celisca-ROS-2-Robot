#!/bin/bash
# usage: run_all.sh ROBOT-SIMULATOR-ROUND ...   (default: Stretch 3 and TIAGo, three rounds each)
# RGB-D fetch in the two-room lab, Nav2 carrying the block through the doorway.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r59-rooms-fetch-20261226
mkdir -p $D/results
if [ $# = 0 ]; then
  for n in 1 2 3; do set -- "$@" stretch3-pybullet-$n stretch3-isaac-$n tiago-mujoco-$n tiago-pybullet-$n tiago-isaac-$n; done
fi
# One lock for the whole round: a case that queued on its own could wait past its limit and never run.
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
for c in "$@"; do
  /usr/bin/grep -q "^$c exit=" $D/progress.txt 2>/dev/null && continue
  IFS=- read -r robot simulator n <<< "$c"
  case $robot in stretch3) id=asset_hello_stretch3 probe=joint_head_pan ;; tiago) id=asset_pal_tiago probe=head_1_joint ;; esac
  mkdir -p $W/$c
  timeout --signal=INT 1500 \
    python3 scripts/run_with_launch.py --log $W/$c/launch.log --launch \
    "robot_model:=$id simulator:=$simulator mode:=nav map_name:=mobile_fetch_lab_rooms allow_experimental_assets:=true" \
    -- python3 scripts/arm_pick_place_check.py --robot $id --object fetch_block --support drop_table \
    --pose-source rgbd --transit nav2 --probe-interlock --probe-joint $probe --ready-timeout 400 --task-timeout 900 \
    > $D/results/$c.json 2> $W/$c/check.err < /dev/null 9>&-
  echo "$c exit=$? $(date -Is)" >> $D/progress.txt
  receipt=$(python3 -c "import json,sys; print((json.load(open(sys.argv[1])).get('result') or {}).get('receipt') or '')" $D/results/$c.json)
  [ -f "$receipt" ] && cp "$receipt" $D/results/$c-receipt.json
  sleep 3
done
echo ALLDONE >> $D/progress.txt
