#!/bin/bash
# Does the terrain's declared friction cure the walkers' uphill stops on Isaac? 18 missions at fixed goals with the
# installed runtime, then the same 18 with terrain_friction.patch. Rules in README.md.
E=docs/status/evidence/r12-isaac-terrain-friction-2027-01-01; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-isaac-terrain-friction-20270101; mkdir -p "$OUT/before" "$OUT/after"
RUNTIME=src/robot_lab_isaac/python/robot_lab_isaac/isaac_runtime.py
PY=/workspace/molar/installs/IsaacSim-6.0.1/_build/linux-aarch64/release/python.sh
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
revision() { { git rev-parse HEAD; git status --short; sha256sum $RUNTIME src/robot_lab_navigation/launch/navigation.launch.py; } > "$OUT/$1/revision.txt"; }
ramp() {
  local preload; preload=$(python3 -c "from robot_lab_utils.isaac_env import isaac_preload_libraries as p; print(p('$PY'))")
  LD_PRELOAD=$preload ACCEPT_EULA=YES OMNI_KIT_ACCEPT_EULA=YES timeout 900 "$PY" $E/ramp_probe.py \
    "$OUT/ramp_$1.json" "$PWD/$RUNTIME" > "$OUT/ramp_$1.log" 2>&1 < /dev/null 9>&-
  note "$1 ramp exit=$?"
}
mission() { # set simulator robot map seed goals
  local name=$3_$2_$4_seed$5 body= base=base
  [ "$3" = unitree_b2 ] && body="--body 1.10 0.50"
  [ "$3" = unitree_g1_29dof ] && base=pelvis
  CHECK_ARGS="--base $base --max-yaw-error-deg 0 --seed $5 $body --goal-a $6 $7 --goal-b $8 $9" \
  EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose" \
    timeout --signal=INT 1800 scripts/sim_nav_mission.sh "$2" "$3" "$4" "$OUT/$1/$name.json" \
    > "$OUT/$1/$name.txt" 2>&1 < /dev/null 9>&-
  note "$1 $name exit=$?"
}
round() {
  local simulator robot map seed ax ay bx by
  while read -r simulator robot map seed ax ay bx by; do
    mission "$1" "$simulator" "$robot" "$map" "$seed" "$ax" "$ay" "$bx" "$by"
  done < $E/cells.txt
}
ramp before; revision before; round before
git apply $E/terrain_friction.patch || { note "PATCH FAILED"; exit 1; }
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -p no:cacheprovider src/robot_lab_bringup/test/test_gait_terrain.py -k isaac \
  > "$OUT/tests.txt" 2>&1 9>&- || { note "TESTS FAILED"; exit 1; }
colcon build --packages-select robot_lab_isaac > "$OUT/build.log" 2>&1 9>&- || { note "BUILD FAILED"; exit 1; }
source install/setup.bash
ramp after; revision after; round after
note "terrain friction lines $(cat "$OUT"/after/*.launch.log | grep -c 'declared friction')"
note ALLDONE
