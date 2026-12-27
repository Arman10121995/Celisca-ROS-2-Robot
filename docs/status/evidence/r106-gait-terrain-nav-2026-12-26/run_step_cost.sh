#!/bin/bash
# Time Bullet's steps on the relief: one thread, about five minutes. Runs beside a policy training or
# with the physics lock, never beside a simulator round.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/r106-gait-terrain-nav-20261226-step-cost; mkdir -p "$RUN"
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock
until flock -n 9 || pgrep -f '[r]obot_lab_adapter.legged_train train' >/dev/null; do sleep 20; done
timeout 1800 nice -n 19 python3 "$HERE/docs/status/evidence/r106-gait-terrain-nav-2026-12-26/pybullet_step_cost.py" "$RUN"
echo "exit=$?"
