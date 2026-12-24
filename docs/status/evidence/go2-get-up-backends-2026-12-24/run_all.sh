#!/bin/bash
D=$(cd "$(dirname "$0")" && pwd)
for n in 1 2 3; do for sim in isaac gazebo mujoco; do
  bash $D/run_case.sh $sim $sim-back-$n 0 3.0; sleep 3
  bash $D/run_case.sh $sim $sim-push800-$n 800 0; sleep 3
done; done
echo ALLDONE >> $D/progress.txt
