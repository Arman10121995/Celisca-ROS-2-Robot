#!/bin/bash
# First missions of the robots with a walking policy on PyBullet: apply launch.patch, build, test, the walking screen of
# five robots, then 24 missions at goals recorded on the other simulators. The patch stays applied afterwards.
E=docs/status/evidence/r12-pybullet-walking-2027-01-01; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-pybullet-walking-20270101; mkdir -p "$OUT/missions" "$OUT/motion"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
undo() { note "$1"; git apply -R $E/launch.patch; note STOPPED; exit 1; }
git apply $E/launch.patch || { note "PATCH FAILED"; note STOPPED; exit 1; }
colcon build --packages-select robot_lab_pybullet robot_lab_gui > "$OUT/build.log" 2>&1 9>&- || undo "BUILD FAILED"
source install/setup.bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1 timeout 900 python3 -m pytest -q -p no:cacheprovider \
  src/robot_lab_bringup/test/test_legged_navigation_launch.py src/robot_lab_bringup/test/test_mode_capability.py \
  > "$OUT/tests.txt" 2>&1 < /dev/null 9>&- || undo "TESTS FAILED"
{ git rev-parse HEAD; git status --short; sha256sum src/robot_lab_pybullet/python/robot_lab_pybullet/*.py \
    src/robot_lab_robots/config/robots.yaml src/robot_lab_bringup/launch/simulated_robot.launch.py; } > "$OUT/missions/revision.txt"
for robot in unitree_go2 unitree_a1 unitree_b2 unitree_g1_29dof unitree_go2w; do
  speed=0.4; mode=slam
  [ $robot = unitree_b2 ] && speed=0.6   # below 0.5 m/s the B2 hardly walks on any simulator
  [ $robot = unitree_go2w ] && mode=loc  # its only walking mode
  timeout --signal=INT --kill-after=60 900 python3 scripts/legged_motion_screen.py --robot $robot --simulator pybullet --mode $mode \
    --forward $speed --turn 0.8 --output "$OUT/motion/$robot" > "$OUT/motion/$robot.txt" 2>&1 < /dev/null 9>&-
  note "motion $robot exit=$?"
done
mission() { # robot map seed goals
  local name=$1_pybullet_$2_seed$3 base=base body=
  case $1 in unitree_g1_29dof) base=pelvis;; unitree_b2) body="--body 1.10 0.50";; esac
  CHECK_ARGS="--base $base --max-yaw-error-deg 0 --seed $3 $body --goal-a $4 $5 --goal-b $6 $7" \
  EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose" \
    timeout --signal=INT 1800 scripts/sim_nav_mission.sh pybullet "$1" "$2" "$OUT/missions/$name.json" \
    > "$OUT/missions/$name.txt" 2>&1 < /dev/null 9>&-
  note "$name exit=$?"
}
while read -r robot map seed ax ay bx by; do mission "$robot" "$map" "$seed" "$ax" "$ay" "$bx" "$by"; done < $E/cells.txt
note ALLDONE
