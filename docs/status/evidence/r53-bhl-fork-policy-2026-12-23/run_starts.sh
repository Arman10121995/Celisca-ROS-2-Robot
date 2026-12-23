#!/bin/bash
# How often the walk falls as the command comes on: the 60 s walk (run_long.sh) fell 0.6 s after its start, none of the
# nine 10 s runs did. Ten starts of the default and of the upstream checkpoint, then three walks held 40 s from a corner
# that leaves room for them (60 s at 0.25 m/s does not fit the 12 m room).
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source install/setup.bash; export ROS_DOMAIN_ID=117
R=/workspace/molar/robot_lab_runtime/r53-bhl-fork-20261223
screen() { name=$1; shift; O=$R/$name; mkdir -p $O
  flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock \
    timeout -k 60 3600 python3 scripts/bhl_policy_screen.py --out $O "$@"
  echo "$name exit=$? $(date -Is)" >> $D/progress.txt; cp $O/summary.json $D/results/$name.json; }
starts=(); for i in 1 2 3 4 5 6 7 8 9 10; do starts+=(--case walk$i=0.25,0); done
screen starts-default "${starts[@]}"
screen starts-vendor --policy-dir vendor "${starts[@]}"
screen walk-40s --hold 40 --case walk1=0.25,0 --case walk2=0.25,0 --case walk3=0.25,0 \
  --launch-arg spawn_x:=-3.0 --launch-arg spawn_y:=-5.0
echo "starts ALLDONE" >> $D/progress.txt
