#!/bin/bash
# V2: Bumperbot mission on residential_demo with its new grid and ground spawn (0, -1.2, 0.1); four backends, goal seed 1.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v2-spawn-height-20261201/residential
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for sim in gazebo mujoco pybullet isaac; do
  out="$RUN/${sim}_residential_demo_seed1.json"
  [ -s "$out" ] || CHECK_ARGS="--seed 1" flock -w 3600 "$LOCK" timeout --signal=INT 1800 \
    "$HERE/scripts/sim_nav_mission.sh" $sim bumperbot residential_demo "$out" > "$out.run.log" 2>&1
  echo "$sim:residential_demo exit=$?" >> "$DIR/progress-residential.txt"; sleep 3
done
echo ALLDONE >> "$DIR/progress-residential.txt"
