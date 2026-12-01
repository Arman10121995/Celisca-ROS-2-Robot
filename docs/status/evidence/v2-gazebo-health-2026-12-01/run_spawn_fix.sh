#!/bin/bash
# V2: Gazebo simple_office after lowering its spawn from z 0.5 to 0.1 m, goal seeds 1-3, health monitor recording.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v2-simple-office-floor-20261201
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for seed in 1 2 3; do
  out="$RUN/spawn01_seed${seed}.json"
  [ -s "$out" ] || CHECK_ARGS="--seed $seed" flock -w 3600 "$LOCK" timeout --signal=INT 1800 \
    "$HERE/scripts/sim_nav_mission.sh" gazebo bumperbot simple_office "$out" localization_health:=true > "$out.run.log" 2>&1
  echo "spawn01 seed$seed exit=$?" >> "$DIR/progress-spawn-fix.txt"; sleep 3
done
echo ALLDONE >> "$DIR/progress-spawn-fix.txt"
