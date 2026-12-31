#!/bin/bash
# The walking robots on MuJoCo with the previous contacts, then with sticking_contacts.patch, at the same goals:
# 26 hill missions, a flat mission, the stop test and the walking screen per robot, the Go2 stairs and two get-ups.
E=docs/status/evidence/r12-mujoco-foot-creep-2026-12-31; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-mujoco-foot-creep-20261231; mkdir -p "$OUT/before" "$OUT/after"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
SPAWNER=src/robot_lab_mujoco/python/robot_lab_mujoco/mujoco_spawner.py
# One lock for the whole round: nothing may change the build between the two halves.
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
build() { colcon build --packages-select robot_lab_mujoco > "$OUT/$1/build.log" 2>&1 9>&- || { note "BUILD FAILED $1"; exit 1; }
  { git rev-parse HEAD; git status --short; sha256sum $SPAWNER; } > "$OUT/$1/revision.txt"; }
mission() { # set robot map seed [goals]
  local name=$2_mujoco_$3_seed$4 base=base body=
  case $2 in unitree_g1_29dof) base=pelvis;; unitree_b2) body="--body 1.10 0.50";; esac
  CHECK_ARGS="--base $base --max-yaw-error-deg 0 --seed $4 $body $5" \
  EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose" \
    timeout --signal=INT 1800 scripts/sim_nav_mission.sh mujoco "$2" "$3" "$OUT/$1/$name.json" \
    > "$OUT/$1/$name.txt" 2>&1 < /dev/null 9>&-
  note "$1 $name exit=$?"
}
get_up() { # set robot height seconds spawn_y roll pitch launch arguments
  timeout --signal=INT 900 python3 scripts/run_with_launch.py --log "$OUT/$1/get_up_$2.launch.log" --warmup 3 --launch \
    "robot_model:=$2 simulator:=mujoco mode:=loc map_name:=nav_empty spawn_y:=$5 spawn_roll:=$6 spawn_pitch:=$7 $8" \
    -- python3 scripts/screen_get_up.py --stand-height "$3" --seconds "$4" --drive 0.3 --out "$OUT/$1/get_up_$2.trace.json" \
    > "$OUT/$1/get_up_$2.json" 2> "$OUT/$1/get_up_$2.err" < /dev/null 9>&-
  note "$1 get_up $2 exit=$?"
}
round() {
  local set=$1 robot map seed ax ay bx by speed
  while read -r robot map seed ax ay bx by; do
    mission "$set" "$robot" "$map" "$seed" "--goal-a $ax $ay --goal-b $bx $by"
  done < $E/cells.txt
  for robot in unitree_a1 unitree_go2 unitree_b2 unitree_g1_29dof; do
    mission "$set" $robot nav_obstacle 1
    timeout --signal=INT --kill-after=60 1200 python3 docs/status/evidence/v4-terrain-nav-moe-2026-12-25/stop_screen.py \
      --robot $robot --simulator mujoco --map generated_hills_legged --output "$OUT/$set/stop_$robot" \
      > "$OUT/$set/stop_$robot.txt" 2>&1 < /dev/null 9>&-
    note "$set stop $robot exit=$?"
  done
  for robot in unitree_a1 unitree_go2 unitree_b2 unitree_g1_29dof unitree_go2w; do
    speed=0.3; [ $robot = unitree_b2 ] && speed=0.6  # the B2 stands still at 0.3 m/s
    timeout --signal=INT --kill-after=60 900 python3 scripts/legged_motion_screen.py --robot $robot --simulator mujoco --forward $speed \
      --output "$OUT/$set/motion_$robot" > "$OUT/$set/motion_$robot.txt" 2>&1 < /dev/null 9>&-
    note "$set motion $robot exit=$?"
  done
  for speed in 0.4 0.6 0.8; do
    timeout --signal=INT 1200 python3 scripts/run_with_launch.py --log "$OUT/$set/stairs_$speed.launch.log" --warmup 20 --launch \
      "robot_model:=unitree_go2 simulator:=mujoco mode:=loc map_name:=terrain_stairs legged_policy:=go2_moe_cts spawn_x:=-7.5 spawn_y:=-4.0" \
      -- python3 scripts/screen_stairs.py --hold-line --speed $speed --rise 0.18 --stop-x 0.4 --out "$OUT/$set/stairs_$speed.json" \
      > "$OUT/$set/stairs_$speed.txt" 2>&1 < /dev/null 9>&-
    note "$set stairs $speed exit=$?"
  done
  get_up "$set" unitree_go2 0.32 40 -4.5 3.0 0.0 "legged_recovery_policy:=go2_get_up"
  get_up "$set" unitree_g1_29dof 0.76 50 -3.0 0.0 1.5 "legged_policy:=g1_robomimic_locomotion legged_recovery_policy:=g1_get_up"
}
build before; round before
git apply $E/sticking_contacts.patch || { note "PATCH FAILED"; exit 1; }
build after; round after
note ALLDONE
