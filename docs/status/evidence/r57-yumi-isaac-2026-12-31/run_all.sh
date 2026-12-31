#!/bin/bash
# Build the Isaac spawner with box finger pads, then repeat the YuMi's Isaac rounds.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-yumi-isaac-20261231; mkdir -p $W $D/results
[ $# -gt 0 ] || set -- cube offset arch camera
R=asset_yumi
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
colcon build --packages-select robot_lab_isaac > $W/build.log 2>&1 9>&- || { echo "BUILD FAILED" >> $D/progress.txt; exit 1; }
{ git rev-parse HEAD; git status --short; sha256sum src/robot_lab_bringup/scripts/urdf_pick_place.py \
  src/robot_lab_robots/config/installed_overlays.yaml \
  src/robot_lab_utils/robot_lab_utils/gazebo_display.py \
  install/robot_lab_isaac/lib/python3.10/site-packages/robot_lab_isaac/isaac_spawner.py; } > $D/revision.txt
for c in "$@"; do
  /usr/bin/grep -q "^$c exit=" $D/progress.txt 2>/dev/null && continue
  mkdir -p $W/$c
  case $c in
    cube) MAP=arm_pick_place_lab; CHECK="arm_pick_place_repeat.py --object pickup_cube --spread 0.08 --task-timeout 300";;
    camera) MAP=arm_pick_place_lab; CHECK="arm_camera_pick_place_repeat.py";;
    offset) MAP=arm_pick_place_offset; CHECK="arm_pick_place_repeat.py --object pickup_offset --spread 0.05 --task-timeout 300";;
    arch) MAP=arm_pick_place_compound_arch; CHECK="arm_pick_place_repeat.py --object pickup_stepped_arch --spread 0.05 --task-timeout 300";;
  esac
  timeout --signal=INT 5400 \
    python3 scripts/run_with_launch.py --log $W/$c/launch.log --launch \
    "robot_model:=$R simulator:=isaac mode:=display map_name:=$MAP spawn_x:=0.07 spawn_y:=0.12 allow_experimental_assets:=true" \
    -- python3 scripts/$CHECK --robot $R --seed 1 --ready-timeout 400 \
    > $D/results/$c.json 2> $W/$c/check.err < /dev/null 9>&-
  echo "$c exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done
echo ALLDONE >> $D/progress.txt
