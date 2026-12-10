#!/bin/bash
# Allegro bench cycle on Isaac, three runs (after the spawn-position fix).
DIR=$(cd "$(dirname "$0")" && pwd)
for n in 1 2 3; do WARMUP=60 bash "$DIR/run_case.sh" isaac isaac-$n; done
echo "isaac ALLDONE" >> "$DIR/progress.txt"
