#!/bin/bash
# 24 PyBullet missions with the softened and the exact motor law in turn (law.patch), then the verdict by judge.py.
# If the exact law is adopted, the patch stays in the source and the new file stays installed.
E=docs/status/evidence/r12-pybullet-pd-law-2027-01-02; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-pybullet-pd-law-20270102/missions; mkdir -p "$OUT/softened" "$OUT/exact" "$OUT/law"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
stop() { note "$1"; note STOPPED; exit 1; }
SOURCE=src/robot_lab_pybullet/python/robot_lab_pybullet/joint_pd.py
INSTALLED=install/robot_lab_pybullet/lib/python3.10/site-packages/robot_lab_pybullet/joint_pd.py
git diff --quiet HEAD -- src/robot_lab_pybullet src/robot_lab_navigation/config/robots src/robot_lab_robots/config/robots.yaml \
  || stop "SETTINGS ARE NOT COMMITTED"
cmp -s $SOURCE $INSTALLED || stop "INSTALLED LAW IS NOT THE COMMITTED ONE"
cp $SOURCE "$OUT/law/softened.py"
git apply $E/law.patch || stop "PATCH DOES NOT APPLY"
cp $SOURCE "$OUT/law/exact.py"; git apply -R $E/law.patch || stop "PATCH NOT REMOVED"
trap 'cp "$OUT/law/softened.py" $INSTALLED' EXIT
{ git rev-parse HEAD; git status --short; sha256sum "$OUT"/law/*.py src/robot_lab_robots/config/robots.yaml; } > "$OUT/revision.txt"
while read -r robot map seed ax ay bx by; do
  for law in softened exact; do
    cp "$OUT/law/$law.py" $INSTALLED
    name=${robot}_pybullet_${map}_seed$seed; base=base; body=
    case $robot in unitree_g1_29dof) base=pelvis;; unitree_b2) body="--body 1.10 0.50";; esac
    CHECK_ARGS="--base $base --max-yaw-error-deg 0 --seed $seed $body --goal-a $ax $ay --goal-b $bx $by" \
    EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose" \
      timeout --signal=INT 1800 scripts/sim_nav_mission.sh pybullet "$robot" "$map" "$OUT/$law/$name.json" \
      > "$OUT/$law/$name.txt" 2>&1 < /dev/null 9>&-
    note "$law $name exit=$?"
  done
done < $E/cells.txt
if python3 $E/judge.py "$OUT" > "$OUT/verdict.txt" 2>&1; then
  git apply $E/law.patch && cp $SOURCE $INSTALLED && trap - EXIT && note "EXACT LAW ADOPTED"
else
  note "SOFTENED LAW KEPT"
fi
note ALLDONE
