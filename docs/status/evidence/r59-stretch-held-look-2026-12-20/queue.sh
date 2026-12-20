#!/bin/bash
# Stretch 3 camera fetches with the held-object measurement: one case per argument
# (<simulator>-<n>[-walled]), run from the runtime folder.
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1
R=/workspace/molar/robot_lab_runtime/r59-stretch-held-look-20261220
E=/workspace/molar/ros_ws/bumperbot_ws/docs/status/evidence/r59-stretch-held-look-2026-12-20
mkdir -p $R/fetch
for case in "$@"; do
  if [[ $case == *walled ]]; then
    MODE=nav MAP=mobile_fetch_lab_walled LAUNCH_EXTRA="allow_experimental_assets:=true" \
      EXTRA="--pose-source rgbd --transit nav2 --probe-interlock --probe-joint joint_head_pan" $E/run_fetch.sh "${case%%-*}" "$case"
  else
    EXTRA="--pose-source rgbd --probe-interlock --probe-joint joint_head_pan" $E/run_fetch.sh "${case%%-*}" "$case"
  fi
  receipt=$(python3 -c "import json;print(json.load(open('$R/fetch/$case/report.json'))['result'].get('receipt',''))" 2>/dev/null)
  [ -n "$receipt" ] && cp "$receipt" "$R/fetch/$case/receipt.json"
  echo "$case $(cat $R/fetch/$case/exit.txt)" >> $R/progress.txt
done
echo done >> $R/progress.txt
