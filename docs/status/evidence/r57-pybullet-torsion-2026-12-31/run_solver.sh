#!/bin/bash
# Repeat the 2F-140's PyBullet tasks, seeds 1 and 2, with 1000 solver iterations (rules in README.md).
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-pybullet-solver-20261231; O=$D/results-solver; mkdir -p $W $O
R=asset_robotiq140_fer
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
grep -q "pybullet_solver_iterations: 1000" src/robot_lab_robots/config/installed_overlays.yaml || git apply $D/solver_iterations.patch \
  || { echo "PATCH FAILED" >> $O/progress.txt; exit 1; }
colcon build --packages-select robot_lab_pybullet > $W/build.log 2>&1 9>&- || { echo "BUILD FAILED" >> $O/progress.txt; exit 1; }
{ git rev-parse HEAD; git status --short; sha256sum src/robot_lab_bringup/scripts/urdf_pick_place.py \
  src/robot_lab_robots/config/installed_overlays.yaml \
  install/robot_lab_pybullet/lib/python3.10/site-packages/robot_lab_pybullet/{pybullet_spawner,grip_contacts}.py; } > $O/revision.txt
for s in 1 2; do for c in box arch cube offset camera; do
  n=$c-$s; /usr/bin/grep -q "^$n exit=" $O/progress.txt 2>/dev/null && continue
  mkdir -p $W/$n
  case $c in
    cube) MAP=arm_pick_place_lab; CHECK="arm_pick_place_repeat.py --object pickup_cube --spread 0.08 --task-timeout 300";;
    box) MAP=arm_pick_place_wide; CHECK="arm_pick_place_repeat.py --object pickup_box --spread 0.06 --task-timeout 300";;
    camera) MAP=arm_pick_place_lab; CHECK="arm_camera_pick_place_repeat.py";;
    offset) MAP=arm_pick_place_offset; CHECK="arm_pick_place_repeat.py --object pickup_offset --spread 0.05 --task-timeout 300";;
    arch) MAP=arm_pick_place_compound_arch; CHECK="arm_pick_place_repeat.py --object pickup_stepped_arch --spread 0.05 --task-timeout 300";;
  esac
  begin=$SECONDS
  timeout --signal=INT 5400 \
    python3 scripts/run_with_launch.py --log $W/$n/launch.log --launch \
    "robot_model:=$R simulator:=pybullet mode:=display map_name:=$MAP allow_experimental_assets:=true" \
    -- python3 scripts/$CHECK --robot $R --seed $s --ready-timeout 400 \
    > $O/$n.json 2> $W/$n/check.err < /dev/null 9>&-
  # The simulator reports the count it really uses; a case without "1000" is invalid.
  echo "$n exit=$? $((SECONDS - begin)) s, $(grep -o 'solver iterations: [0-9]*' $W/$n/launch.log | head -1) $(date -Is)" >> $O/progress.txt; sleep 3
done; done
echo ALLDONE >> $O/progress.txt
