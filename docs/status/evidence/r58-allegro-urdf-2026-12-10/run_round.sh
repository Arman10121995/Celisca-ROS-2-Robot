#!/bin/bash
# Allegro bench cycle: three runs on PyBullet, then three on Isaac.
DIR=$(cd "$(dirname "$0")" && pwd)
for n in 1 2 3; do bash "$DIR/run_case.sh" pybullet pybullet-$n; done
for n in 1 2 3; do WARMUP=60 bash "$DIR/run_case.sh" isaac isaac-$n; done
echo "round ALLDONE" >> "$DIR/progress.txt"
