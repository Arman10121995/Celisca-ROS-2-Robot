#!/bin/bash
D=$(cd "$(dirname "$0")" && pwd)
for n in 1 2 3; do for sim in mujoco isaac; do
  bash $D/run_case.sh $sim $sim-back-$n 0 0 -1.5; sleep 3
  bash $D/run_case.sh $sim $sim-front-$n 0 0 1.5; sleep 3
  bash $D/run_case.sh $sim $sim-side-$n 0 1.5 0; sleep 3
  bash $D/run_case.sh $sim $sim-push-$n 800 0 0; sleep 3
done; done
echo ALLDONE >> $D/progress.txt
