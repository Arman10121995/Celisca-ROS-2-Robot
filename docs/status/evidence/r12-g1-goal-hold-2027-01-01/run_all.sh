#!/bin/bash
# The G1 steps back to its goal while it turns there (hold.patch, g1.patch): step probe on three simulators, then 24 missions.
# Compared with the latest recorded runs of the same goals (README).
E=docs/status/evidence/r12-g1-goal-hold-2027-01-01; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-g1-goal-hold-20270101; mkdir -p "$OUT/after" "$OUT/probe"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
stop() { note "$1"; note STOPPED; exit 1; }
for round in r12-heightfield-feet-20270101 r12-other-clocks-20270101; do
  /usr/bin/grep -q ALLDONE /workspace/molar/robot_lab_runtime/$round/progress.txt || stop "$round IS NOT COMPLETE"
done
for simulator in pybullet mujoco isaac; do
  timeout --signal=INT --kill-after=60 1800 python3 docs/status/evidence/r12-sidestep-2027-01-01/sidestep_probe.py unitree_g1_29dof $simulator \
    "$OUT/probe" --speeds 0.3 0.4 > "$OUT/probe/$simulator.txt" 2>&1 < /dev/null 9>&-
  note "probe $simulator exit=$?"
done
SPEED=$(python3 $E/choose_speed.py "$OUT"/probe/unitree_g1_29dof_{pybullet,mujoco,isaac}.json 2> "$OUT/probe/speed.txt") || stop "NO STEP SPEED"
note "speed $SPEED"
git apply --check $E/hold.patch && git apply --check $E/g1.patch || stop "PATCH DOES NOT APPLY"
git apply $E/hold.patch
colcon build --symlink-install --packages-select robot_lab_controller --cmake-args -DBUILD_TESTING=ON > "$OUT/build.log" 2>&1 9>&- || stop "BUILD FAILED"
ctest --test-dir build/robot_lab_controller -R "goal_hold|sidestep|closest_approach|goal_latch|goal_poses" --output-on-failure > "$OUT/ctest.txt" 2>&1 9>&- \
  || stop "TESTS FAILED"
source install/setup.bash
git apply $E/g1.patch
CONFIG=src/robot_lab_navigation/config/robots/unitree_g1_29dof.yaml
sed -i "s/hold_speed: 0.3/hold_speed: $SPEED/" $CONFIG
{ git rev-parse HEAD; git status --short; sha256sum src/robot_lab_navigation/launch/navigation.launch.py $CONFIG src/robot_lab_controller/src/goal_latching_rpp.cpp; } > "$OUT/after/revision.txt"
while read -r simulator map run seed ax ay bx by; do
  name=unitree_g1_29dof_${simulator}_${map}_seed$run
  CHECK_ARGS="--base pelvis --max-yaw-error-deg 0 --seed $seed --goal-a $ax $ay --goal-b $bx $by" \
  EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose" \
    timeout --signal=INT 2400 scripts/sim_nav_mission.sh "$simulator" unitree_g1_29dof "$map" "$OUT/after/$name.json" \
    > "$OUT/after/$name.txt" 2>&1 < /dev/null 9>&-
  note "after $name exit=$?"
done < $E/cells.txt
# The setting waits for the verdict; the plugin stays, off by default.
sed -i "s/hold_speed: $SPEED/hold_speed: 0.3/" $CONFIG
git apply -R $E/g1.patch || note "PATCH NOT REMOVED"
note ALLDONE
