#!/bin/bash
# Rounded clock stamps on MuJoCo and Isaac: apply other-bridges.patch, build, then one run of each kind of task (README).
E=docs/status/evidence/r12-other-clocks-2027-01-01; OLD=docs/status/evidence; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-other-clocks-20270101; mkdir -p "$OUT"/{missions,arms,marine}
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
/usr/bin/grep -q sim_stamp src/robot_lab_isaac/python/robot_lab_isaac/isaac_spawner.py || git apply $E/other-bridges.patch \
  || { note "PATCH FAILED"; exit 1; }
colcon build --packages-select robot_lab_mujoco robot_lab_isaac > "$OUT/build.log" 2>&1 9>&- || { note "BUILD FAILED"; exit 1; }
{ git rev-parse HEAD; git status --short; git diff HEAD -- src | sha256sum; } > "$OUT/revision.txt"

while read -r simulator robot map seed ax ay bx by; do
  name=${robot}_${simulator}_${map}_seed$seed; base=base; body=()
  [ "$robot" = bumperbot ] && base=base_footprint
  [ "$robot" = unitree_b2 ] && body=(--body 1.10 0.50)
  CHECK_ARGS="--base $base --max-yaw-error-deg 0 --seed $seed ${body[*]} --goal-a $ax $ay --goal-b $bx $by" \
  EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /amcl_pose" \
    timeout --signal=INT 1800 scripts/sim_nav_mission.sh "$simulator" "$robot" "$map" "$OUT/missions/$name.json" \
    > "$OUT/missions/$name.txt" 2>&1 < /dev/null 9>&-
  note "$name exit=$?"
done < $E/cells.txt

for simulator in mujoco isaac; do
  timeout --signal=INT 5400 python3 scripts/run_with_launch.py --log "$OUT/arms/$simulator.launch.log" --launch \
    "robot_model:=asset_franka_panda_panda simulator:=$simulator mode:=display map_name:=arm_pick_place_lab allow_experimental_assets:=true" \
    -- python3 scripts/arm_pick_place_repeat.py --object pickup_cube --spread 0.08 --task-timeout 300 \
    --robot asset_franka_panda_panda --seed 1 --ready-timeout 400 \
    > "$OUT/arms/cube-franka_panda_panda-$simulator.json" 2> "$OUT/arms/$simulator.err" < /dev/null 9>&-
  note "arm $simulator exit=$?"
  timeout --signal=INT 2400 python3 $OLD/r107-amphibious-isaac-2026-12-08/run_shore_roundtrip.py $simulator \
    "$OUT/marine/shore-$simulator" 1500 900 > "$OUT/marine/shore-$simulator.txt" 2>&1 < /dev/null 9>&-
  note "shore $simulator exit=$?"
done

# The two underwater plants have their own launch files: launch in a group of its own, probe, stop the group.
underwater() {
  setsid ros2 launch robot_lab_bringup "$2" gui:=false rviz:=false simulator:=mujoco > "$OUT/marine/$1.launch.log" 2>&1 < /dev/null 9>&- &
  local group=$!
  CASE_OUTPUT="$OUT/marine/$1" CASE_BACKEND=mujoco timeout --signal=INT 600 python3 "$3" > "$OUT/marine/$1.txt" 2>&1 < /dev/null 9>&-
  note "$1 exit=$?"
  kill -INT -- -$group 2>/dev/null; sleep 15; kill -KILL -- -$group 2>/dev/null
}
underwater rov marine_simulator.launch.py $OLD/marine-mujoco-currents-2026-11-14/rov_probe.py
underwater auv auv_simulator.launch.py $OLD/r104-tethys-mujoco-2026-11-19/auv_probe.py
timeout --signal=INT 600 python3 scripts/screen_native_counterpart.py --output "$OUT/native" > "$OUT/native.txt" 2>&1 < /dev/null 9>&-
note "native octopod exit=$?"
note ALLDONE
