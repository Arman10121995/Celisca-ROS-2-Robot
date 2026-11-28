#!/bin/bash
# V2: the Bumperbot nav mission (sim_nav_mission.sh: detour, cancel, resume, near-obstacle goal) on three maps not yet
# in the four-backend repeat, one shared lock hold per cell.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v2-more-maps-20261128
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for map in nav_warehouse simple_office small_house; do for sim in gazebo mujoco pybullet isaac; do
  out="$RUN/${sim}_bumperbot_${map}.json"
  [ -s "$out" ] || flock -w 1800 "$LOCK" timeout --signal=INT 1800 "$HERE/scripts/sim_nav_mission.sh" $sim bumperbot $map "$out" > "$out.run.log" 2>&1
  echo "$sim bumperbot $map exit=$?" >> "$DIR/progress.txt"; sleep 3
done; done
echo ALLDONE >> "$DIR/progress.txt"
