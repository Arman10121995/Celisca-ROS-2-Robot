#!/bin/bash
# Ten seeded moves per <object>-<simulator> (cube or box), one receipt per round.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-robotiq140-20261226
[ $# -gt 0 ] || set -- {cube,box}-{mujoco,pybullet,gazebo,isaac}
# One lock for the whole round: a case that queued on its own could wait past its limit and never run.
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
for c in "$@"; do
  /usr/bin/grep -q "^$c exit=" $D/progress.txt 2>/dev/null && continue
  mkdir -p $W/$c
  case $c in
    cube-*) MAP=arm_pick_place_lab; OBJECT="pickup_cube --spread 0.08";;
    box-*) MAP=arm_pick_place_wide; OBJECT="pickup_box --spread 0.06";;
  esac
  timeout --signal=INT 3000 \
    python3 scripts/run_with_launch.py --log $W/$c/launch.log --launch \
    "robot_model:=asset_robotiq140_fer simulator:=${c#*-} mode:=display map_name:=$MAP allow_experimental_assets:=true" \
    -- python3 scripts/arm_pick_place_repeat.py --robot asset_robotiq140_fer --object $OBJECT --seed 1 --ready-timeout 400 --task-timeout 300 \
    > $D/results/$c.json 2> $W/$c/check.err < /dev/null 9>&-
  echo "$c exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done
echo ALLDONE >> $D/progress.txt
