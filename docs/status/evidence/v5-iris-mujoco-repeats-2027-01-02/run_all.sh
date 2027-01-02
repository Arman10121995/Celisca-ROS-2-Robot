#!/bin/bash
# V5: the Iris flights that failed on 2027-01-02, after their repairs, and four that passed. Holds the physics lock for the whole round.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v5-iris-mujoco-repeats-20270102
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117; cd "$HERE" || exit 1
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
# Installs the landing balls and the sturdier estimator restart; the swarm round before this one used the old package.
nice -n 5 colcon build --packages-select robot_lab_adapter > "$RUN/build.log" 2>&1 9>&- || { echo "build failed" | tee "$RUN/progress.txt"; exit 2; }
for module in px4_mujoco_plant px4_sitl_runtime; do
  installed=$(python3 -c "import importlib.util as u; print(u.find_spec('robot_lab_adapter.$module').origin)")
  cmp "src/robot_lab_adapter/robot_lab_adapter/$module.py" "$installed" || { echo "$module is not rebuilt" | tee "$RUN/progress.txt"; exit 2; }
done
git rev-parse HEAD > "$RUN/commit.txt"
timeout --signal=INT 5000 python3 scripts/world_flight_probe.py --goals "$DIR/goals.json" --output "$RUN/flights" \
  < /dev/null > "$RUN/progress.txt" 2>&1 9>&-
echo "ALLDONE exit=$?" >> "$RUN/progress.txt"
