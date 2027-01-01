#!/bin/bash
# Lateral response of the three dogs' policies on every simulator the hill missions use.
E=docs/status/evidence/r12-sidestep-2027-01-01; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-sidestep-20270101/probe; mkdir -p "$OUT"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
for c in unitree_go2:mujoco unitree_go2:gazebo unitree_go2:isaac unitree_a1:mujoco unitree_a1:isaac unitree_b2:mujoco unitree_b2:isaac; do
  timeout --signal=INT 1200 python3 $E/sidestep_probe.py "${c%:*}" "${c#*:}" "$OUT" > "$OUT/${c/:/_}.txt" 2>&1 < /dev/null 9>&-
  echo "$c exit=$? $(date -Is)" >> "$OUT/progress.txt"
done
echo "ALLDONE $(date -Is)" >> "$OUT/progress.txt"
