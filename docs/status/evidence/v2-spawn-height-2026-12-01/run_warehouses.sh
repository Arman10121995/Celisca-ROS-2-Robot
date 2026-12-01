#!/bin/bash
# V2: Bumperbot mission on warehouse_demo and bigger_warehouse after their placeholder grids were replaced by generated ones
# and their spawns lowered to 0.1 m; four backends, goal seed 1, health monitor recording, one lock hold per cell.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v2-spawn-height-20261201/warehouses
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for map in warehouse_demo bigger_warehouse; do for sim in gazebo mujoco pybullet isaac; do
  out="$RUN/${sim}_${map}_seed1.json"
  [ -s "$out" ] || CHECK_ARGS="--seed 1" flock -w 3600 "$LOCK" timeout --signal=INT 1800 \
    "$HERE/scripts/sim_nav_mission.sh" $sim bumperbot $map "$out" localization_health:=true > "$out.run.log" 2>&1
  echo "$sim:$map exit=$?" >> "$DIR/progress-warehouses.txt"; sleep 3
done; done
echo ALLDONE >> "$DIR/progress-warehouses.txt"
