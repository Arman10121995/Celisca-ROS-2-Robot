#!/bin/bash
# The 26 MuJoCo hill missions of the A1, Go2, B2 and G1 (cells.txt) with the older collision routine on heightfields.
# Compared with the last recorded run of the same goals (README).
E=docs/status/evidence/r12-heightfield-feet-2027-01-01; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-heightfield-feet-20270101; mkdir -p "$OUT/after"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
colcon build --packages-select robot_lab_mujoco > "$OUT/build.log" 2>&1 9>&- || { note "BUILD FAILED"; exit 1; }
PYTHONPATH=$PYTHONPATH:/home/molar1/bumperbot_ws/.venv/lib/python3.10/site-packages PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1 \
  python3 -m pytest -q -p no:cacheprovider src/robot_lab_mujoco/test/test_heightfield_feet.py src/robot_lab_mujoco/test/test_sticking_contacts.py \
  > "$OUT/tests.txt" 2>&1 9>&- || { note "TESTS FAILED"; exit 1; }
{ git rev-parse HEAD; git status --short; } > "$OUT/after/revision.txt"
while read -r robot map seed ax ay bx by; do
  name=${robot}_mujoco_${map}_seed$seed; base=base body=()
  [ "$robot" = unitree_g1_29dof ] && base=pelvis
  [ "$robot" = unitree_b2 ] && body=(--body 1.10 0.50)
  CHECK_ARGS="--base $base --max-yaw-error-deg 0 --seed $seed ${body[*]} --goal-a $ax $ay --goal-b $bx $by" \
  EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose" \
    timeout --signal=INT 1800 scripts/sim_nav_mission.sh mujoco "$robot" "$map" "$OUT/after/$name.json" \
    > "$OUT/after/$name.txt" 2>&1 < /dev/null 9>&-
  note "after $name exit=$?"
done < $E/cells.txt
note ALLDONE
