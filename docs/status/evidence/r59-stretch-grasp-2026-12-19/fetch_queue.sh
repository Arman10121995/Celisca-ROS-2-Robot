#!/bin/bash
# Stretch 3 mobile fetch (Display, straight legs) in mobile_fetch_lab, with both interlock probes.
cd /workspace/molar/robot_lab_runtime/stretch-grasp-20261219
for case in "$@"; do
  EXTRA="--probe-interlock --probe-joint joint_head_pan" ./run_fetch.sh "${case%-*}" "$case"
  receipt=$(python3 -c "import json;print(json.load(open('fetch/$case/report.json'))['result'].get('receipt',''))" 2>/dev/null)
  [ -n "$receipt" ] && cp "$receipt" "fetch/$case/receipt.json"
done
