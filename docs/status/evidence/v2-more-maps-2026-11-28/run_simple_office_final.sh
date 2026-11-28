#!/bin/bash
# V2: simple_office on all four backends after the two fixes (two-slice grid with the floor board;
# world <plane> as a slab whose top face is the plane), one shared lock hold per cell.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v2-more-maps-20261128/final
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for sim in gazebo mujoco pybullet isaac; do
  out="$RUN/${sim}_bumperbot_simple_office.json"
  if [ -s "$out" ]; then echo "$sim bumperbot simple_office skipped (exists)" >> "$DIR/progress-final.txt"; continue; fi
  flock -w 3600 "$LOCK" timeout --signal=INT 1800 "$HERE/scripts/sim_nav_mission.sh" $sim bumperbot simple_office "$out" > "$out.run.log" 2>&1
  echo "$sim bumperbot simple_office exit=$?" >> "$DIR/progress-final.txt"; sleep 3
done
echo ALLDONE >> "$DIR/progress-final.txt"
