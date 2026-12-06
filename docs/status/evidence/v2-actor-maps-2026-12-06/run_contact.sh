#!/bin/bash
# V9: Bumperbot parked on walker_east's path in nav_dynamic (spawn 6.5, -2), no goal, 70 s of simulation;
# check_actor_contact.py reports by truth whether the walker shoves it. COLLIDE=true|false; CELLS selects backends.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v2-actor-maps-20261206/contact
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
WORLD=$HERE/src/robot_lab_maps/maps/nav_dynamic/worlds/nav_dynamic.world
for collide in ${COLLIDE:-true false}; do for sim in ${CELLS:-gazebo mujoco pybullet isaac}; do
  out="$RUN/${sim}_collide-${collide}.json"
  [ -s "$out" ] && continue
  CHECKER="$HERE/scripts/check_actor_contact.py" CHECK_ARGS="--world $WORLD" flock -w 3600 "$LOCK" timeout --signal=INT 1200 \
    "$HERE/scripts/sim_nav_mission.sh" $sim bumperbot nav_dynamic "$out" actor_collisions:=$collide \
    spawn_x:=6.5 spawn_y:=-2.0 spawn_yaw:=0.0 > "$out.run.log" 2>&1
  echo "$sim collide=$collide exit=$?" >> "$DIR/progress-contact.txt"; sleep 3
done; done
echo ALLDONE >> "$DIR/progress-contact.txt"
