#!/bin/bash
# First screen: which setting removes the Home offset.
D=$(cd "$(dirname "$0")" && pwd)
"$D/run_probe.sh" base '{}'
"$D/run_probe.sh" sc-off '{"self_collision": false}'
"$D/run_probe.sh" sc-on '{"self_collision": true}'
"$D/run_probe.sh" nograv '{"gravity": false}'
"$D/run_probe.sh" solver64 '{"solver": [64, 16]}'
"$D/run_probe.sh" arm1e-3 '{"armature": 0.001}'
echo "queue1 done $(date -Is)" >> "$D/progress.txt"
