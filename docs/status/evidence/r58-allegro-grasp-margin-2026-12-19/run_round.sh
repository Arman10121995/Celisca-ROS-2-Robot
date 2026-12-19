#!/bin/bash
# Three runs on PyBullet, then three on Isaac.
DIR=$(cd "$(dirname "$0")" && pwd)
echo "# build at $(git -C "$DIR" rev-parse --short HEAD) plus the working-tree allegro_bench grasp" >> "$DIR/progress.txt"
for n in 1 2 3; do bash "$DIR/run_case.sh" pybullet pybullet-$n; done
for n in 1 2 3; do WARMUP=60 bash "$DIR/run_case.sh" isaac isaac-$n; done
echo "round ALLDONE" >> "$DIR/progress.txt"
