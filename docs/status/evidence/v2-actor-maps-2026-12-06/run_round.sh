#!/bin/bash
# V2: Bumperbot mission in nav_dynamic (three walking people, actor_collisions:=true) on each backend,
# with check_actor_visibility.py beside it. CELLS="sim:seed ..." selects runs; one lock hold per run.
# VARIANT=encounters GOAL_ARGS="--goal-a 7 -7 --goal-b 7.3 3" sends the robot through two walkers' paths.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v2-actor-maps-20261206/${VARIANT:-main}
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
WORLD=$HERE/src/robot_lab_maps/maps/nav_dynamic/worlds/nav_dynamic.world
MAP=$HERE/src/robot_lab_maps/maps/nav_dynamic/maps/map.yaml
source "$HERE/scripts/ssd_env.sh" > /dev/null; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
for cell in ${CELLS:-gazebo:1 mujoco:1 pybullet:1 isaac:1}; do
  sim=${cell%%:*}; seed=${cell#*:}; out="$RUN/${sim}_nav_dynamic_seed${seed}.json"
  [ -s "$out" ] && continue
  # The probe waits for /scan; started after the lock is free so it cannot hold it.
  flock -w 3600 "$LOCK" true
  timeout --signal=INT 2400 python3 "$HERE/scripts/check_actor_visibility.py" "$WORLD" "$MAP" "$out.actors.json" &
  PROBE=$!
  CHECK_ARGS="--seed $seed ${GOAL_ARGS:-}" flock -w 3600 "$LOCK" timeout --signal=INT 1800 \
    "$HERE/scripts/sim_nav_mission.sh" $sim bumperbot nav_dynamic "$out" actor_collisions:=true ${EXTRA_ARGS:-} > "$out.run.log" 2>&1
  status=$?
  kill -INT $PROBE 2>/dev/null; wait $PROBE
  echo "$cell exit=$status" >> "$DIR/progress-${VARIANT:-main}.txt"; sleep 3
done
echo ALLDONE >> "$DIR/progress-${VARIANT:-main}.txt"
