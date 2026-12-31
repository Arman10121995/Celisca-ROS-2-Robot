#!/bin/bash
# Apply the new cube heading, test it, then run camera rounds as <arm>-<simulator>-<seed>.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source /opt/ros/humble/setup.bash; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r57-camera-heading-20261231; mkdir -p $W $D/results
[ $# -gt 0 ] || set -- yumi-isaac-1 yumi-isaac-2 umi_fer-isaac-1 umi_fer-pybullet-1 robotiq_fer-gazebo-1 robotiq140_fer-mujoco-1
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
if git apply --check $D/heading.patch 2>/dev/null; then git apply $D/heading.patch
elif ! git apply --check -R $D/heading.patch 2>/dev/null; then echo "PATCH FAILED" >> $D/progress.txt; exit 1; fi
V=/home/molar1/bumperbot_ws/.venv/lib/python3.10/site-packages
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=$PYTHONPATH:$V python3 -m pytest -q -p no:cacheprovider \
  src/robot_lab_utils/test/test_rgbd_boxes.py src/robot_lab_mujoco/test/test_mujoco_pickup_rgbd.py \
  src/robot_lab_pybullet/test/test_pickup_rgbd.py > $W/tests.log 2>&1 9>&- \
  || { git apply -R $D/heading.patch; echo "TESTS FAILED, patch removed" >> $D/progress.txt; exit 1; }
{ git rev-parse HEAD; git status --short; sha256sum src/robot_lab_utils/robot_lab_utils/rgbd_boxes.py \
  src/robot_lab_bringup/scripts/urdf_pick_place.py src/robot_lab_robots/config/installed_overlays.yaml; } > $D/revision.txt
for c in "$@"; do
  /usr/bin/grep -q "^$c exit=" $D/progress.txt 2>/dev/null && continue
  IFS=- read -r ARM SIM SEED <<< "$c"; mkdir -p $W/$c
  [ $ARM = yumi ] && SPAWN="spawn_x:=0.07 spawn_y:=0.12" || SPAWN=
  timeout --signal=INT 5400 \
    python3 scripts/run_with_launch.py --log $W/$c/launch.log --launch \
    "robot_model:=asset_$ARM simulator:=$SIM mode:=display map_name:=arm_pick_place_lab $SPAWN allow_experimental_assets:=true" \
    -- python3 scripts/arm_camera_pick_place_repeat.py --robot asset_$ARM --seed $SEED --ready-timeout 400 \
    > $D/results/$c.json 2> $W/$c/check.err < /dev/null 9>&-
  echo "$c exit=$? $(date -Is)" >> $D/progress.txt; sleep 3
done
echo ALLDONE >> $D/progress.txt
