#!/bin/bash
# Build the arm repairs, switch on the grip friction of the two Robotiq grippers, then repeat the failed rounds.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-arm-repairs-20261231; mkdir -p $W $D/results
[ $# -gt 0 ] || set -- {cube,box,camera}-robotiq140_fer-gazebo camera-robotiq_fer-gazebo \
  {camera,both}-franka_panda_panda-{mujoco,pybullet,gazebo,isaac}
# One lock for the whole round: nothing may change the build or the overlay between two cases.
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
OVERLAY=src/robot_lab_robots/config/installed_overlays.yaml
{ colcon build --packages-select robot_lab_mujoco &&
  cmake --build build/robot_lab_maps --target robot_lab_coupled_joints; } > $W/build.log 2>&1 9>&- \
  || { echo "BUILD FAILED" >> $D/progress.txt; exit 1; }
# The previous plugin refuses these keys on a turning finger joint, so they follow the build.
/usr/bin/grep -q "^      gazebo_grip_pads:" $OVERLAY || git apply $D/overlay.patch \
  || { echo "OVERLAY FAILED" >> $D/progress.txt; exit 1; }
{ git rev-parse HEAD; git status --short; sha256sum src/robot_lab_bringup/scripts/urdf_pick_place.py $OVERLAY \
  build/robot_lab_maps/librobot_lab_coupled_joints.so; } > $D/revision.txt
for c in "$@"; do
  /usr/bin/grep -q "^$c exit=" $D/progress.txt 2>/dev/null && continue
  mkdir -p $W/$c; SIM=${c##*-}; TASK=${c%%-*}; R=${c#*-}; R=asset_${R%-*}
  case $TASK in
    cube) MAP=arm_pick_place_lab; CHECK="arm_pick_place_repeat.py --object pickup_cube --spread 0.08 --task-timeout 300";;
    box) MAP=arm_pick_place_wide; CHECK="arm_pick_place_repeat.py --object pickup_box --spread 0.06 --task-timeout 300";;
    camera) MAP=arm_pick_place_lab; CHECK="arm_camera_pick_place_repeat.py";;
    both) MAP=arm_pick_place_two_view; CHECK="arm_camera_pick_place_repeat.py --camera-both-ways";;
  esac
  timeout --signal=INT 5400 \
    python3 scripts/run_with_launch.py --log $W/$c/launch.log --launch \
    "robot_model:=$R simulator:=$SIM mode:=display map_name:=$MAP allow_experimental_assets:=true" \
    -- python3 scripts/$CHECK --robot $R --seed 1 --ready-timeout 400 \
    > $D/results/$c.json 2> $W/$c/check.err < /dev/null 9>&-
  echo "$c exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done
echo ALLDONE >> $D/progress.txt
