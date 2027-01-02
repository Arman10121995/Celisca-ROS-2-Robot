#!/bin/bash
# The 2F-140's tables with the gentle carry, as <task>-<simulator>-<seed>. Needs the rebuilt robot_lab_mujoco.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-gentle-carry-20270102; mkdir -p $W $D/results
[ $# -gt 0 ] || set -- {box,arch,cube,offset,camera}-pybullet-{1,2} {box,arch}-{mujoco,gazebo,isaac}-1
R=asset_robotiq140_fer
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
P=install/robot_lab_mujoco/lib/python3.10/site-packages/robot_lab_mujoco/arm_pick_place.py
[ -f $P ] || P=$(python3 -c 'import robot_lab_mujoco.arm_pick_place as m; print(m.__file__)')
cmp -s $P src/robot_lab_mujoco/python/robot_lab_mujoco/arm_pick_place.py || { echo "PLANNER NOT REBUILT" >> $D/progress.txt; exit 1; }
{ git rev-parse HEAD; git status --short; sha256sum src/robot_lab_bringup/scripts/urdf_pick_place.py \
  src/robot_lab_robots/config/installed_overlays.yaml $P; } > $D/revision.txt
for c in "$@"; do
  /usr/bin/grep -q "^$c exit=" $D/progress.txt 2>/dev/null && continue
  IFS=- read -r TASK SIM SEED <<< "$c"; mkdir -p $W/$c
  case $TASK in
    cube) MAP=arm_pick_place_lab; CHECK="arm_pick_place_repeat.py --object pickup_cube --spread 0.08 --task-timeout 300";;
    box) MAP=arm_pick_place_wide; CHECK="arm_pick_place_repeat.py --object pickup_box --spread 0.06 --task-timeout 300";;
    camera) MAP=arm_pick_place_lab; CHECK="arm_camera_pick_place_repeat.py";;
    offset) MAP=arm_pick_place_offset; CHECK="arm_pick_place_repeat.py --object pickup_offset --spread 0.05 --task-timeout 300";;
    arch) MAP=arm_pick_place_compound_arch; CHECK="arm_pick_place_repeat.py --object pickup_stepped_arch --spread 0.05 --task-timeout 300";;
  esac
  timeout --signal=INT 5400 \
    python3 scripts/run_with_launch.py --log $W/$c/launch.log --launch \
    "robot_model:=$R simulator:=$SIM mode:=display map_name:=$MAP allow_experimental_assets:=true" \
    -- python3 scripts/$CHECK --robot $R --seed $SEED --ready-timeout 400 \
    > $D/results/$c.json 2> $W/$c/check.err < /dev/null 9>&-
  echo "$c exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done
echo ALLDONE >> $D/progress.txt
