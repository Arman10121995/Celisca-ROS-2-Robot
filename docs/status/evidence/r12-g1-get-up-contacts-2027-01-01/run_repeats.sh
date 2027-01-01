#!/bin/bash
# After run_all.sh. G1: two more 800 N pushes per contact setting, because one push per setting did not topple it.
# Go2: rule 1's repeats, the same push three times with the old motor law, and both laws at 600 N, which should leave it
# clear of the wall that stopped it after two of its three 800 N pushes.
E=docs/status/evidence/r12-g1-get-up-contacts-2027-01-01; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-g1-get-up-contacts-20270101/repeats; mkdir -p "$OUT"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
build() { colcon build --packages-select robot_lab_mujoco robot_lab_adapter >> "$OUT/build.log" 2>&1 9>&- || { note "BUILD FAILED"; exit 1; }; }
fall() {  # tag, height, seconds, launch arguments
  timeout --signal=INT 900 python3 scripts/run_with_launch.py --log "$OUT/$1.launch.log" --warmup 3 --launch \
    "simulator:=mujoco mode:=loc map_name:=nav_empty go2_perturbation_start_s:=10 go2_perturbation_duration_s:=0.2 $4" \
    -- python3 scripts/screen_get_up.py --stand-height $2 --seconds $3 --drive 0.3 --out "$OUT/$1.trace.json" \
    > "$OUT/$1.json" 2> "$OUT/$1.err" < /dev/null 9>&-
  note "$1 exit=$?"; sleep 3
}
G1="robot_model:=unitree_g1_29dof spawn_y:=-3.0 legged_policy:=g1_robomimic_locomotion legged_recovery_policy:=g1_get_up"
GO2="robot_model:=unitree_go2 spawn_y:=-4.5 legged_recovery_policy:=go2_get_up"
for n in 4 5; do for c in true false; do
  fall g1_sticking_${c}_push_$n 0.76 50 "$G1 mujoco_sticking_contacts:=$c go2_perturbation_force_n:=800"
done; done
for n in 1 2 3; do fall go2_new_push600_$n 0.32 40 "$GO2 go2_perturbation_force_n:=600"; done
git apply -R $E/gains.patch || { note "PATCH FAILED"; exit 1; }; build
for n in 1 2 3; do fall go2_old_push600_$n 0.32 40 "$GO2 go2_perturbation_force_n:=600"; done
for n in 1 2 3; do fall go2_old_push800_$n 0.32 40 "$GO2 go2_perturbation_force_n:=800"; done
git apply $E/gains.patch || { note "PATCH NOT RESTORED"; exit 1; }; build
note ALLDONE
