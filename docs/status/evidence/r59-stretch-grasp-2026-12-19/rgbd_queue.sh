#!/bin/bash
# Stretch 3 camera-guided fetch: build, then one case per argument (<simulator>-<n>[-walled]).
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1
R=/workspace/molar/robot_lab_runtime/stretch-rgbd-20261220
flock -w 7200 /workspace/molar/robot_lab_runtime/physics-qualification.lock \
  colcon build --packages-select robot_lab_robots robot_lab_bringup > $R/build.log 2>&1
echo "build $?" >> $R/build.log
cd $R
for case in "$@"; do
  if [[ $case == truth-* ]]; then
    EXTRA="--probe-interlock --probe-joint joint_head_pan" ./run_fetch_rgbd.sh "$(echo $case | cut -d- -f2)" "$case"
  elif [[ $case == *walled ]]; then
    MODE=nav MAP=mobile_fetch_lab_walled LAUNCH_EXTRA="allow_experimental_assets:=true" \
      EXTRA="--pose-source rgbd --transit nav2 --probe-interlock --probe-joint joint_head_pan" ./run_fetch_rgbd.sh "${case%%-*}" "$case"
  else
    EXTRA="--pose-source rgbd --probe-interlock --probe-joint joint_head_pan" ./run_fetch_rgbd.sh "${case%%-*}" "$case"
  fi
  receipt=$(python3 -c "import json;print(json.load(open('fetch/$case/report.json'))['result'].get('receipt',''))" 2>/dev/null)
  [ -n "$receipt" ] && cp "$receipt" "fetch/$case/receipt.json"
done
echo done > $R/finished
