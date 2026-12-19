#!/bin/bash
# Stretch 3 Nav2 fetch transit in mobile_fetch_lab_walled: build the new map, then one PyBullet case per argument.
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1
R=/workspace/molar/robot_lab_runtime/stretch-grasp-20261219
flock -w 7200 /workspace/molar/robot_lab_runtime/physics-qualification.lock \
  colcon build --packages-select robot_lab_maps robot_lab_bringup robot_lab_registry robot_lab_robots > $R/walled-build.log 2>&1
echo "build $?" >> $R/walled-build.log
cd $R
for case in "$@"; do
  MODE=nav MAP=mobile_fetch_lab_walled LAUNCH_EXTRA="allow_experimental_assets:=true" \
    EXTRA="--transit nav2 --probe-interlock --probe-joint joint_head_pan" ./run_fetch_mode.sh "${case%%-*}" "walled-$case"
  receipt=$(python3 -c "import json;print(json.load(open('fetch/walled-$case/report.json'))['result'].get('receipt',''))" 2>/dev/null)
  [ -n "$receipt" ] && cp "$receipt" "fetch/walled-$case/receipt.json"
done
echo done > $R/walled-finished
