#!/bin/bash
# The LEAP round: three cycles per backend.
DIR=$(cd "$(dirname "$0")" && pwd)
for n in 1 2 3; do "$DIR/run_case.sh" pybullet pybullet-$n; done
for n in 1 2 3; do WARMUP=60 "$DIR/run_case.sh" isaac isaac-$n; done
echo "round ALLDONE" >> "$DIR/progress.txt"
