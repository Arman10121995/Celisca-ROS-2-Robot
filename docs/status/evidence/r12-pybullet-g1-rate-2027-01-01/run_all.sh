#!/bin/bash
# The G1 on PyBullet at 500 Hz (the second run of each goal; round 2 of r12-pybullet-clock has the first) and then, with
# rate.patch applied, at 1000 Hz (both runs). Rules in README.md.
E=docs/status/evidence/r12-pybullet-g1-rate-2027-01-01; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-pybullet-g1-rate-20270101; mkdir -p "$OUT/500" "$OUT/1000"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
stop() { note "$1"; note STOPPED; exit 1; }
/usr/bin/grep -q ALLDONE /workspace/molar/robot_lab_runtime/r12-pybullet-clock-20270101/progress.txt || stop "ROUND 2 IS NOT COMPLETE"
revision() { { git rev-parse HEAD; git status --short; sha256sum src/robot_lab_robots/config/robots.yaml \
  src/robot_lab_bringup/launch/simulated_robot.launch.py src/robot_lab_pybullet/python/robot_lab_pybullet/*.py; } > "$OUT/$1/revision.txt"; }
screen() { # setting run
  timeout --signal=INT --kill-after=60 1200 python3 scripts/legged_motion_screen.py --robot unitree_g1_29dof --simulator pybullet \
    --mode slam --forward 0.4 --turn 0.8 --output "$OUT/$1/motion$2" > "$OUT/$1/motion$2.txt" 2>&1 < /dev/null 9>&-
  note "$1 motion$2 exit=$?"
}
missions() { # setting run
  while read -r robot map seed ax ay bx by; do
    local name=${robot}_pybullet_${map}_seed${seed}_run$2
    CHECK_ARGS="--base pelvis --max-yaw-error-deg 0 --seed $seed --goal-a $ax $ay --goal-b $bx $by" \
    EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose" \
      timeout --signal=INT 2400 scripts/sim_nav_mission.sh pybullet "$robot" "$map" "$OUT/$1/$name.json" \
      > "$OUT/$1/$name.txt" 2>&1 < /dev/null 9>&-
    note "$1 $name exit=$?"
  done < $E/cells.txt
}
revision 500; screen 500 2; missions 500 2
git apply --check $E/rate.patch || stop "PATCH DOES NOT APPLY"
git apply $E/rate.patch
revision 1000; screen 1000 1; screen 1000 2; missions 1000 1; missions 1000 2
note ALLDONE
