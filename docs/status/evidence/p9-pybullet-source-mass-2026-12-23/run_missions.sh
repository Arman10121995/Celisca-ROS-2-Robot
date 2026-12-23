#!/bin/bash
# P9, third round: measured PyBullet missions repeated at the source mass. The oomwoo vacuum jobs (V1) and the
# Bumperbot Nav2 mission (V2), one lock hold per job.
HERE=/workspace/molar/ros_ws/bumperbot_ws
RUN=/workspace/molar/robot_lab_runtime/p9-source-mass-20261223/missions; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
SIMS=pybullet "$HERE/docs/status/evidence/v1-vacuum-backends-2026-11-21/run_jobs.sh" "$RUN"
for robot in bumperbot labbot; do for map in nav_obstacle nav_maze; do
  out="$RUN/pybullet_${robot}_${map}.json"
  flock -w 1800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 1800 \
    "$HERE/scripts/sim_nav_mission.sh" pybullet $robot $map "$out" > "$out.run.log" 2>&1
  echo "pybullet $robot $map exit=$?" >> "$RUN/progress.txt"; sleep 3
done; done
echo MISSIONSDONE >> "$RUN/progress.txt"
