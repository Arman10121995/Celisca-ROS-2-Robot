#!/bin/bash
# P9, second round: the tracked robot on /key_vel (its manual topic) and two repeats of the cells that differed.
source "$(dirname "$0")/run_round.sh" lib
FIRST=$RUN
for i in 2 3; do
  RUN=$FIRST/repeat$i; mkdir -p "$RUN"
  for which in before after; do
    for robot in lab_tracked lab_tracked_articulated; do drive $robot $which --cmd-topic /key_vel; done
    for robot in bumperbot oomwoo asset_turtlebot4_standard asset_turtlebot4_lite; do drive $robot $which; done
    arm asset_kinova $which
    gait hexapod_ros2 $which
  done
done
echo ALLDONE >> "$RUN/progress.txt"
