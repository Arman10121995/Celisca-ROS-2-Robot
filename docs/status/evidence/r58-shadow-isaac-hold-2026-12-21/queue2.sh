#!/bin/bash
# Second screen: the Menagerie Shadow armature (0.0002 kg m^2 on every joint) and a middle value.
D=$(cd "$(dirname "$0")" && pwd)
"$D/run_probe.sh" arm2e-4 '{"armature": 0.0002}'
"$D/run_probe.sh" arm5e-4 '{"armature": 0.0005}'
"$D/run_probe.sh" base-view '{}'
echo "queue2 done $(date -Is)" >> "$D/progress.txt"
