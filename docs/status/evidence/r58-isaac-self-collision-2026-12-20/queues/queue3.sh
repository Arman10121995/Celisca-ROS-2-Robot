#!/bin/bash
D=/workspace/molar/ros_ws/bumperbot_ws/docs/status/evidence/r58-isaac-self-collision-2026-12-20
source /workspace/molar/ros_ws/bumperbot_ws/scripts/ssd_env.sh >/dev/null 2>&1
$D/run_probe.sh leap world '{"self_collision":null,"world":true,"stages":[[{"joint_12":1.57,"joint_14":0.25,"joint_15":0.0},6],[{"joint_1":1.85,"joint_2":0,"joint_3":0,"joint_5":1.85,"joint_6":0,"joint_7":0,"joint_9":1.85,"joint_10":0,"joint_11":0},7]]}'
$D/run_probe.sh leap air '{"self_collision":null,"world":false,"stages":[[{"joint_12":1.57,"joint_14":0.25,"joint_15":0.0},6],[{"joint_1":1.85,"joint_2":0,"joint_3":0,"joint_5":1.85,"joint_6":0,"joint_7":0,"joint_9":1.85,"joint_10":0,"joint_11":0},7]]}'
