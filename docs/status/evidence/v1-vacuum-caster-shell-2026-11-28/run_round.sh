#!/bin/bash
# V1: the November 10 vacuum jobs on all four backends after the oomwoo caster clearance (2 mm) and shell friction (0.2),
# plus a second MuJoCo rooms run; one lock hold per job (run_jobs.sh of the 11-21 round).
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v1-vacuum-caster-shell-20261128; export ROS_DOMAIN_ID=117
SIMS="mujoco pybullet isaac gazebo" "$HERE/docs/status/evidence/v1-vacuum-backends-2026-11-21/run_jobs.sh" "$RUN" 
cp "$RUN/progress.txt" "$DIR/progress.txt"
mkdir -p "$RUN/repeat"; SIMS=mujoco "$HERE/docs/status/evidence/v1-vacuum-backends-2026-11-21/run_jobs.sh" "$RUN/repeat"
cp "$RUN/repeat/progress.txt" "$DIR/progress-repeat.txt"
