#!/bin/bash
# Three PyBullet and three Isaac cycles of the Robotiq bench.
DIR=$(cd "$(dirname "$0")" && pwd)
for s in pybullet isaac; do for n in 1 2 3; do bash "$DIR/run_case.sh" $s $s-$n; done; done
echo "round ALLDONE" >> "$DIR/progress.txt"
