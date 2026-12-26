#!/bin/bash
# Twenty camera-guided grasps, ten in each direction, per <arm>-<simulator>, one receipt per round.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-place-camera-20261226; mkdir -p $D/results
[ $# -gt 0 ] || set -- {robotiq_fer,yumi,franka_panda_panda}-{mujoco,pybullet,gazebo,isaac}
for c in "$@"; do
  mkdir -p $W/$c; R=asset_${c%-*}
  [ $R = asset_yumi ] && SPAWN="spawn_x:=0.07 spawn_y:=0.12" || SPAWN=
  flock -w 604800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 5400 \
    python3 scripts/run_with_launch.py --log $W/$c/launch.log --launch \
    "robot_model:=$R simulator:=${c##*-} mode:=display map_name:=arm_pick_place_two_view $SPAWN allow_experimental_assets:=true" \
    -- python3 scripts/arm_camera_pick_place_repeat.py --robot $R --camera-both-ways --seed 1 --ready-timeout 400 \
    > $D/results/$c.json 2> $W/$c/check.err < /dev/null
  echo "$c exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done
echo ALLDONE >> $D/progress.txt
