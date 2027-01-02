#!/bin/bash
# R10.3: three flights each with three and four drones, without PX4's camera-stream plugin.
# Holds the physics lock for the whole round and rebuilds the adapter first.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v7-aerial-swarm-repaired-20270102
ROUND=docs/status/evidence/v7-aerial-swarm-repaired-2027-01-02; SESSIONS=/workspace/molar/robot_lab_runtime/aerial_sessions
mkdir -p "$RUN"; export ROS_DOMAIN_ID=117; cd "$HERE" || exit 1
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
nice -n 5 colcon build --packages-select robot_lab_adapter > "$RUN/build.log" 2>&1 9>&- ||
  { echo "the build failed" | tee "$RUN/progress.txt"; exit 2; }
for module in aerial_swarm_model aerial_swarm_route aerial_swarm_controller aerial_swarm_runtime px4_swarm_worker px4_sitl_runtime; do
  installed=$(python3 -c "import importlib.util as u; print(u.find_spec('robot_lab_adapter.$module').origin)")
  cmp "src/robot_lab_adapter/robot_lab_adapter/$module.py" "$installed" ||
    { echo "robot_lab_adapter is not rebuilt" | tee "$RUN/progress.txt"; exit 2; }
done
git rev-parse HEAD > "$RUN/commit.txt"; : > "$RUN/progress.txt"
for repeat in 1 2 3; do
  for members in 3 4; do
    flight="$RUN/drones${members}_run${repeat}"
    # Ten seconds of counting, once the drones are in the air.
    (sleep 110; exec python3 $ROUND/discovery_rate.py 10417 10 > "$flight.discovery.txt" 2>&1) < /dev/null 9>&- &
    timeout --signal=TERM --kill-after=120 1500 python3 scripts/aerial_swarm_probe.py --members $members \
      --output "$flight.json" < /dev/null > "$flight.log" 2>&1 9>&-
    echo "drones${members}_run${repeat} exit=$? $(ls -dt $SESSIONS/swarm-* | head -n 1 | xargs basename) $(date -Is)" >> "$RUN/progress.txt"
    sleep 5
  done
done
echo "ALLDONE" >> "$RUN/progress.txt"
