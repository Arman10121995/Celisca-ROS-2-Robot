#!/bin/bash
# Rule 3: the two checks lost in the round, three times with each setting, and the Go2W's walking screen in a mode it has.
# The B2 drives to the goals of its lost run every time; in the round the two halves had chosen different ones.
E=docs/status/evidence/r12-mujoco-foot-creep-2026-12-31; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-mujoco-foot-creep-20261231/repeat; mkdir -p "$OUT/before" "$OUT/after"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
SPAWNER=src/robot_lab_mujoco/python/robot_lab_mujoco/mujoco_spawner.py
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
build() { colcon build --packages-select robot_lab_mujoco > "$OUT/$1/build.log" 2>&1 9>&- || { note "BUILD FAILED $1"; exit 1; }
  { git rev-parse HEAD; git status --short; sha256sum $SPAWNER; } > "$OUT/$1/revision.txt"; }
round() {
  local set=$1 n name
  for n in 1 2 3; do
    name=unitree_b2_mujoco_nav_obstacle_seed1_run$n
    CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed 1 --body 1.10 0.50 --goal-a -3.325 -3.925 --goal-b -7.175 -4.775" \
    EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /amcl_pose" \
      timeout --signal=INT 1800 scripts/sim_nav_mission.sh mujoco unitree_b2 nav_obstacle "$OUT/$set/$name.json" \
      > "$OUT/$set/$name.txt" 2>&1 < /dev/null 9>&-
    note "$set $name exit=$?"
    timeout --signal=INT 900 python3 scripts/run_with_launch.py --log "$OUT/$set/get_up_g1_run$n.launch.log" --warmup 3 --launch \
      "robot_model:=unitree_g1_29dof simulator:=mujoco mode:=loc map_name:=nav_empty spawn_y:=-3.0 spawn_roll:=0.0 spawn_pitch:=1.5 legged_policy:=g1_robomimic_locomotion legged_recovery_policy:=g1_get_up" \
      -- python3 scripts/screen_get_up.py --stand-height 0.76 --seconds 50 --drive 0.3 --out "$OUT/$set/get_up_g1_run$n.trace.json" \
      > "$OUT/$set/get_up_g1_run$n.json" 2> "$OUT/$set/get_up_g1_run$n.err" < /dev/null 9>&-
    note "$set get_up g1 run$n exit=$?"
  done
  timeout --signal=INT --kill-after=60 900 python3 scripts/legged_motion_screen.py --robot unitree_go2w --simulator mujoco --mode loc \
    --forward 0.3 --output "$OUT/$set/motion_unitree_go2w" > "$OUT/$set/motion_unitree_go2w.txt" 2>&1 < /dev/null 9>&-
  note "$set motion unitree_go2w exit=$?"
}
grep -q _sticking_contacts $SPAWNER || git apply $E/sticking_contacts.patch || { note "PATCH FAILED"; exit 1; }
build after; round after
git apply -R $E/sticking_contacts.patch || { note "REVERSE FAILED"; exit 1; }
build before; round before
git apply $E/sticking_contacts.patch || { note "PATCH FAILED"; exit 1; }   # leave the tree as it was found
colcon build --packages-select robot_lab_mujoco > "$OUT/build-last.log" 2>&1 9>&- || { note "BUILD FAILED last"; exit 1; }
note ALLDONE
