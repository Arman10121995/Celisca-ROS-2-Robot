#!/bin/bash
# Rule 3 for the B2: its lost mission three times with terrain_friction.patch and three times without it.
E=docs/status/evidence/r12-isaac-terrain-friction-2027-01-01; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-isaac-terrain-friction-20270101/repeats; mkdir -p "$OUT/old" "$OUT/new"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
build() { colcon build --packages-select robot_lab_isaac >> "$OUT/build.log" 2>&1 9>&- || { note "BUILD FAILED"; exit 1; }; }
round() { # set
  local simulator robot map seed ax ay bx by n name
  { git rev-parse HEAD; git status --short; sha256sum install/robot_lab_isaac/lib/python3.10/site-packages/robot_lab_isaac/isaac_runtime.py \
    src/robot_lab_navigation/launch/navigation.launch.py; } > "$OUT/$1/revision.txt"
  for n in 1 2 3; do
    while read -r simulator robot map seed ax ay bx by; do
      name=${robot}_${simulator}_${map}_run${n}_seed$seed
      CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $seed --body 1.10 0.50 --goal-a $ax $ay --goal-b $bx $by" \
      EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose" \
        timeout --signal=INT 1800 scripts/sim_nav_mission.sh "$simulator" "$robot" "$map" "$OUT/$1/$name.json" \
        > "$OUT/$1/$name.txt" 2>&1 < /dev/null 9>&-
      note "$1 $name exit=$? friction lines $(grep -c 'declared friction' "$OUT/$1/$name.json.launch.log")"
    done < $E/cells_repeats.txt
  done
}
round new
git apply -R $E/terrain_friction.patch || { note "PATCH FAILED"; exit 1; }; build
round old
git apply $E/terrain_friction.patch || { note "PATCH NOT RESTORED"; exit 1; }; build
note ALLDONE
