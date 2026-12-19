#!/bin/bash
# Sequential Stretch side-reach pick runs; each copies the node's receipt into its folder.
cd /workspace/molar/robot_lab_runtime/stretch-grasp-20261219
for case in "$@"; do
  sim=${case%-*}
  ./run_case_monitor.sh "$sim" "$case"
  receipt=$(python3 -c "import json;print(json.load(open('$case/report.json'))['result'].get('receipt',''))" 2>/dev/null)
  [ -n "$receipt" ] && cp "$receipt" "$case/receipt.json"
done
