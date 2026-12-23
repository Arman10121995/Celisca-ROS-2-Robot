#!/bin/bash
# go2_moe_cts: the up-and-over course on MuJoCo, then the 18 cm flight and the course on Isaac and Gazebo.
# terrain_stairs_over has no 2D map, so it runs in slam mode; the screen judges simulator truth in both modes.
D=$(cd "$(dirname "$0")" && pwd)
for sim in ${1:-mujoco isaac gazebo}; do for n in 1 2 3; do
  [ $sim = mujoco ] || "$D/run_case.sh" $sim $sim-deck-$n terrain_stairs loc -7.5 0.18 0.6 --stop-x 0.4
  "$D/run_case.sh" $sim $sim-over-$n terrain_stairs_over slam -7.3 0.18 0.6 --over --stop-x 5.9 --seconds 50
done; done
echo "round ALLDONE" >> "$D/progress.txt"
