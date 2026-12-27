#!/bin/bash
# usage: run_all.sh [CASE ...]   (default: all 30; a finished case is skipped)
# Stretch 3 and TIAGo with Regulated Pure Pursuit: 15 missions on nav_obstacle, then 15 fetches through the doorway.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r59-rooms-rpp-20261227
mkdir -p $D/results $W
if [ $# = 0 ]; then
  for kind in nav fetch; do for n in 1 2 3; do
    set -- "$@" $kind-stretch3-pybullet-$n $kind-stretch3-isaac-$n $kind-tiago-mujoco-$n $kind-tiago-pybullet-$n $kind-tiago-isaac-$n
  done; done
fi
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
{ git rev-parse HEAD; git status --short -uno; sha256sum src/robot_lab_navigation/config/robots/asset_{hello_stretch3,pal_tiago}.yaml \
  src/robot_lab_robots/config/installed_overlays.yaml src/robot_lab_bringup/scripts/urdf_pick_place.py \
  src/robot_lab_maps/maps/mobile_fetch_lab_rooms/maps/map.pgm; } > $D/revision.txt
for c in "$@"; do
  /usr/bin/grep -q "^$c exit=" $D/progress.txt 2>/dev/null && continue
  IFS=- read -r kind robot simulator n <<< "$c"
  case $robot in
    stretch3) id=asset_hello_stretch3 probe=joint_head_pan base=base_link radius=0.34 ;;
    tiago) id=asset_pal_tiago probe=head_1_joint base=base_footprint radius=0.30 ;;
  esac
  mkdir -p $W/$c
  if [ $kind = nav ]; then
    CHECK_ARGS="--base $base --robot-radius $radius --seed $n" timeout 1200 \
      scripts/sim_nav_mission.sh $simulator $id nav_obstacle $W/$c/report.json allow_experimental_assets:=true 9>&- < /dev/null
    echo "$c exit=$? $(date -Is)" >> $D/progress.txt
    cp $W/$c/report.json $D/results/$c.json
    log=$W/$c/report.json.launch.log
  else
    timeout --signal=INT 1500 \
      python3 scripts/run_with_launch.py --log $W/$c/launch.log --launch \
      "robot_model:=$id simulator:=$simulator mode:=nav map_name:=mobile_fetch_lab_rooms allow_experimental_assets:=true" \
      -- python3 scripts/arm_pick_place_check.py --robot $id --object fetch_block --support drop_table \
      --pose-source rgbd --transit nav2 --probe-interlock --probe-joint $probe --ready-timeout 400 --task-timeout 900 \
      > $D/results/$c.json 2> $W/$c/check.err < /dev/null 9>&-
    echo "$c exit=$? $(date -Is)" >> $D/progress.txt
    receipt=$(python3 -c "import json,sys; print((json.load(open(sys.argv[1])).get('result') or {}).get('receipt') or '')" $D/results/$c.json)
    [ -f "$receipt" ] && cp "$receipt" $D/results/$c-receipt.json
    log=$W/$c/launch.log
  fi
  # Which local controller really ran.
  echo "$c $(/usr/bin/grep -o 'Created controller : FollowPath of type [A-Za-z_:]*' $log | head -1)" >> $D/controllers.txt
  sleep 3
done
echo ALLDONE >> $D/progress.txt
