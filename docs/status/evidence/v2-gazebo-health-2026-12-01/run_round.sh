#!/bin/bash
# V2: the Gazebo cells that failed on 11-28 (simple_office AMCL drift, small_house reliability) with the
# localization health monitor recording, goal seeds 1-3, one lock hold per run.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v2-gazebo-health-20261201
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for seed in 1 2 3; do for map in ${MAPS:-simple_office small_house}; do
  out="$RUN/${map}_seed${seed}.json"
  [ -s "$out" ] || CHECK_ARGS="--seed $seed" flock -w 3600 "$LOCK" timeout --signal=INT 1800 \
    "$HERE/scripts/sim_nav_mission.sh" gazebo bumperbot $map "$out" localization_health:=true > "$out.run.log" 2>&1
  echo "$map seed$seed exit=$?" >> "$DIR/progress.txt"; sleep 3
done; done
echo ALLDONE >> "$DIR/progress.txt"
