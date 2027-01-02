#!/bin/bash
# R10.3: three flights each with three and four drones. Holds the physics lock for the whole round.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v7-aerial-swarm-20270102
mkdir -p "$RUN"; export ROS_DOMAIN_ID=117; cd "$HERE" || exit 1
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
# The slot order that three and more drones need came with a rebuild queued before this round.
for module in aerial_swarm_model aerial_swarm_route aerial_swarm_controller; do
  installed=$(python3 -c "import importlib.util as u; print(u.find_spec('robot_lab_adapter.$module').origin)")
  cmp "src/robot_lab_adapter/robot_lab_adapter/$module.py" "$installed" ||
    { echo "robot_lab_adapter is not rebuilt" | tee "$RUN/progress.txt"; exit 2; }
done
git rev-parse HEAD > "$RUN/commit.txt"; : > "$RUN/progress.txt"
for repeat in 1 2 3; do
  for members in 3 4; do
    timeout --signal=TERM --kill-after=120 1500 python3 scripts/aerial_swarm_probe.py --members $members \
      --output "$RUN/drones${members}_run${repeat}.json" < /dev/null > "$RUN/drones${members}_run${repeat}.log" 2>&1 9>&-
    echo "drones${members}_run${repeat} exit=$? $(date -Is)" >> "$RUN/progress.txt"
    sleep 5
  done
done
echo "ALLDONE" >> "$RUN/progress.txt"
