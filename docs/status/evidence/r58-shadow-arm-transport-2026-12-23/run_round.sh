#!/bin/bash
# The measured round: the source files the cycle imports (it runs them from src), then three PyBullet cycles and three
# Isaac cycles with the declared defaults, each through run_case.sh under the physics lock.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
cd "$HERE" && sha256sum scripts/hand_transport_cycle.py scripts/provision_hand_arm.py \
  src/robot_lab_mujoco/python/robot_lab_mujoco/hand_transport.py src/robot_lab_mujoco/python/robot_lab_mujoco/arm_pick_place.py \
  src/robot_lab_utils/robot_lab_utils/hand_arm.py src/robot_lab_utils/robot_lab_utils/ur10e.py \
  src/robot_lab_utils/robot_lab_utils/hand_bench.py src/robot_lab_utils/robot_lab_utils/shadow_bench.py \
  src/robot_lab_maps/maps/shadow_ur10e_transport/worlds/shadow_ur10e_transport.world > "$DIR/results/round-sources.sha256"
git -C "$HERE" rev-parse HEAD >> "$DIR/results/round-sources.sha256"
for n in 1 2 3; do "$DIR/run_case.sh" pybullet pybullet-$n; done
for n in 1 2 3; do WARMUP=60 "$DIR/run_case.sh" isaac isaac-$n; done
