#!/bin/bash
# V2: the November 21 mission matrix (scripts/sim_nav_mission.sh: detour goal, cancel, resume, near-obstacle goal,
# judged by truth) for Bumperbot and Labbot on Gazebo, MuJoCo, PyBullet and Isaac, nav_obstacle and nav_maze, with
# seeds 2 and 3 (November used seed 1). One lock hold per run.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v2-nav-seeds-20261207; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for seed in ${SEEDS:-2 3}; do
  for sim in ${SIMS:-gazebo mujoco pybullet isaac}; do
    for robot in ${ROBOTS:-bumperbot labbot}; do
      for map in ${MAPS:-nav_obstacle nav_maze}; do
        name=${sim}_${robot}_${map}_seed$seed
        [ -s "$DIR/runs/$name.json" ] && continue
        CHECK_ARGS="--seed $seed" flock -w 7200 "$LOCK" timeout --signal=INT 1500 \
          bash "$HERE/scripts/sim_nav_mission.sh" "$sim" "$robot" "$map" "$RUN/$name.json" > "$RUN/$name.txt" 2>&1
        echo "$name exit=$?" >> "$DIR/progress.txt"
        sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/$name.json" > "$DIR/runs/$name.json"
      done
    done
  done
done
echo ALLDONE >> "$DIR/progress.txt"
