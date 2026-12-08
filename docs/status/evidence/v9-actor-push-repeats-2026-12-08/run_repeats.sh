#!/bin/bash
# V9: the December 6 walker-shove case (v2-actor-maps-2026-12-06/run_contact.sh) repeated twice more per backend with
# actor_collisions:=true: Bumperbot parked on walker_east's path in nav_dynamic (spawn 6.5, -2), no goal, 70 s, truth.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v9-actor-push-repeats-20261208
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
WORLD=$HERE/src/robot_lab_maps/maps/nav_dynamic/worlds/nav_dynamic.world
for rep in ${REPS:-2 3}; do for sim in ${CELLS:-gazebo mujoco pybullet isaac}; do
  out="$RUN/${sim}_rep-${rep}.json"
  [ -s "$out" ] && continue
  CHECKER="$HERE/scripts/check_actor_contact.py" CHECK_ARGS="--world $WORLD" flock -w 3600 "$LOCK" timeout --signal=INT 1200 \
    "$HERE/scripts/sim_nav_mission.sh" $sim bumperbot nav_dynamic "$out" actor_collisions:=true \
    spawn_x:=6.5 spawn_y:=-2.0 spawn_yaw:=0.0 > "$out.run.log" 2>&1
  echo "$sim rep=$rep exit=$?" >> "$DIR/progress.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$out" > "$DIR/${sim}_rep-${rep}.json" 2>/dev/null; sleep 3
done; done
echo ALLDONE >> "$DIR/progress.txt"
