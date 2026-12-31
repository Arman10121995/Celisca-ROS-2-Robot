#!/bin/bash
# R3.6: which solver setting lets EVE R3 stand still on Isaac, now that its drive wheels have friction (2026-12-31).
# Marks as before: tilt at most 0.01, turn at most 0.02 rad, movement at most 0.02 m in 10 s.
cd /workspace/molar/ros_ws/bumperbot_ws; HERE=docs/status/evidence/r36-eve-2026-12-26
CFG=/workspace/molar/robot_lab_runtime/r36-eve-20261226-r2/isaac_cfg.json
R=/workspace/molar/robot_lab_runtime/r36-eve-20261231-solver; mkdir -p "$R"
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
{ git rev-parse HEAD; sha256sum src/robot_lab_isaac/python/robot_lab_isaac/isaac_runtime.py $HERE/isaac_stability.py; } > "$R/revision.txt"
timeout 3000 python3 $HERE/isaac_stability.py "$CFG" "$R" --only baseline iterations_32_8 no_native_gravity \
  physics_120hz physics_240hz physics_120hz_iterations physics_240hz_iterations 9>&- < /dev/null
echo "exit=$?"
