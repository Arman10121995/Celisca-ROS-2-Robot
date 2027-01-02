#!/bin/bash
# V5: one Iris flight per world of goals.json on MuJoCo. Holds the physics lock for the whole round.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v5-iris-mujoco-worlds-20270102
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117; cd "$HERE" || exit 1
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
# The plant's mesh contact came with a rebuild queued before this round.
for pair in robot_lab_adapter/robot_lab_adapter/px4_mujoco_plant.py robot_lab_mujoco/python/robot_lab_mujoco/world_collision.py; do
  package=${pair%%/*}; module=${pair#*/}; module=${module#python/}
  installed=$(python3 -c "import importlib.util as u; print(u.find_spec('$(echo "${module%.py}" | tr / .)').origin)")
  cmp "src/$pair" "$installed" || { echo "$package is not rebuilt" | tee "$RUN/progress.txt"; exit 2; }
done
git rev-parse HEAD > "$RUN/commit.txt"
timeout --signal=INT 14000 python3 scripts/world_flight_probe.py --goals "$DIR/goals.json" --output "$RUN/flights" \
  < /dev/null > "$RUN/progress.txt" 2>&1 9>&-
echo "ALLDONE exit=$?" >> "$RUN/progress.txt"
