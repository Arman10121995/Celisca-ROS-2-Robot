#!/bin/bash
# V2: (a) Gazebo Bumperbot on the two other nav worlds that spawn at z 0.5 (warehouse_demo, bigger_warehouse), seed 1,
# to check for the simple_office start error; (b) simple_office at its new 0.1 m spawn on MuJoCo, PyBullet and Isaac, seed 1.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v2-spawn-height-20261201
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for cell in ${CELLS:-gazebo:warehouse_demo gazebo:bigger_warehouse mujoco:simple_office pybullet:simple_office isaac:simple_office}; do
  sim=${cell%%:*}; map=${cell#*:}; out="$RUN/${sim}_${map}_seed1.json"
  [ -s "$out" ] || CHECK_ARGS="--seed 1" flock -w 3600 "$LOCK" timeout --signal=INT 1800 \
    "$HERE/scripts/sim_nav_mission.sh" $sim bumperbot $map "$out" > "$out.run.log" 2>&1
  echo "$cell exit=$?" >> "$DIR/progress.txt"; sleep 3
done
echo ALLDONE >> "$DIR/progress.txt"
