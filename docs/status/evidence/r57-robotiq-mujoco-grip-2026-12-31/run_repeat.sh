#!/bin/bash
# Repeat the 2F-140's cube case with the corrected start of a move, and check one more seed for the cube and the arch.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-robotiq-mujoco-grip-20261231/repeat; mkdir -p $W $D/repeat; R=asset_robotiq140_fer
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
{ git rev-parse HEAD; git status --short; sha256sum src/robot_lab_bringup/scripts/urdf_pick_place.py \
  src/robot_lab_robots/config/installed_overlays.yaml \
  install/robot_lab_mujoco/lib/python3.10/site-packages/robot_lab_mujoco/mujoco_spawner.py; } > $D/repeat/revision.txt
for c in cube-1 cube-2 arch-2; do
  mkdir -p $W/$c
  case $c in
    cube-*) MAP=arm_pick_place_lab; ARGS="--object pickup_cube --spread 0.08";;
    arch-*) MAP=arm_pick_place_compound_arch; ARGS="--object pickup_stepped_arch --spread 0.05";;
  esac
  timeout --signal=INT 5400 \
    python3 scripts/run_with_launch.py --log $W/$c/launch.log --launch \
    "robot_model:=$R simulator:=mujoco mode:=display map_name:=$MAP allow_experimental_assets:=true" \
    -- python3 scripts/arm_pick_place_repeat.py $ARGS --task-timeout 300 --robot $R --seed ${c#*-} --ready-timeout 400 \
    > $D/repeat/$c.json 2> $W/$c/check.err < /dev/null 9>&-
  echo "$c exit=$? $(date -Is)" >> $D/repeat/progress.txt; sleep 3
done
echo ALLDONE >> $D/repeat/progress.txt
