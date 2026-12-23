#!/bin/bash
# The repeat of every arm transport on the runner that waits for the arm to stand still (REST_S, REST_RAD): Shadow on
# the UR10e and LEAP on the FER, six Isaac and three PyBullet cycles each, and three Allegro on the FER on PyBullet.
HERE=/workspace/molar/ros_ws/bumperbot_ws; EV=$HERE/docs/status/evidence
SHADOW=$EV/r58-shadow-arm-transport-2026-12-23; LEAP=$EV/r58-leap-arm-transport-2026-12-23; MASS=$EV/r58-hand-source-mass-2026-12-23
cd "$HERE" && { sha256sum scripts/hand_transport_cycle.py scripts/provision_hand_arm.py \
  src/robot_lab_mujoco/python/robot_lab_mujoco/{hand_transport,arm_pick_place,mujoco_spawner}.py \
  src/robot_lab_utils/robot_lab_utils/{hand_arm,ur10e,franka_fer,hand_bench,shadow_bench,leap_bench,allegro_bench}.py \
  src/robot_lab_maps/maps/{shadow_ur10e,leap_fer,allegro_fer}_transport/worlds/*.world; git rev-parse HEAD; } > "$SHADOW/results/rest-round-sources.sha256"
for n in 1 2 3 4 5 6; do WARMUP=60 "$SHADOW/run_case.sh" isaac rest-isaac-$n; done
for n in 1 2 3; do "$SHADOW/run_case.sh" pybullet rest-pybullet-$n; done
for n in 1 2 3 4 5 6; do WARMUP=60 "$LEAP/run_case.sh" isaac rest-isaac-$n; done
for n in 1 2 3; do "$LEAP/run_case.sh" pybullet rest-pybullet-$n; done
for n in 1 2 3; do bash "$MASS/run_case.sh" allegro_fer pybullet allegro_fer-rest-$n; done
