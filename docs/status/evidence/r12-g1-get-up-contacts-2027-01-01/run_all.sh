#!/bin/bash
# Installs gains.patch and lets the G1 and the Go2 fall on MuJoCo: G1 with both contact settings, Go2 with its own.
E=docs/status/evidence/r12-g1-get-up-contacts-2027-01-01; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-g1-get-up-contacts-20270101; mkdir -p "$OUT"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
grep -q mujoco_sticking_contacts src/robot_lab_bringup/launch/simulated_robot.launch.py || { note "NO CONTACT SETTING"; exit 1; }
git apply $E/gains.patch || { note "PATCH FAILED"; exit 1; }
colcon build --packages-select robot_lab_mujoco robot_lab_adapter > "$OUT/build.log" 2>&1 9>&- || { note "BUILD FAILED"; exit 1; }
{ git rev-parse HEAD; git status --short; } > "$OUT/revision.txt"
for t in src/robot_lab_adapter/test/test_r5_2_legged_policy.py src/robot_lab_mujoco/test/test_sticking_contacts.py; do
  PYTHONPATH=$PYTHONPATH:/home/molar1/bumperbot_ws/.venv/lib/python3.10/site-packages PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1 \
    python3 -m pytest -q -p no:cacheprovider $t >> "$OUT/tests.txt" 2>&1 9>&-; note "tests $(basename $t) exit=$?"
done
fall() {  # tag, height, seconds, launch arguments
  timeout --signal=INT 900 python3 scripts/run_with_launch.py --log "$OUT/$1.launch.log" --warmup 3 --launch \
    "simulator:=mujoco mode:=loc map_name:=nav_empty go2_perturbation_start_s:=10 go2_perturbation_duration_s:=0.2 $4" \
    -- python3 scripts/screen_get_up.py --stand-height $2 --seconds $3 --drive 0.3 --out "$OUT/$1.trace.json" \
    > "$OUT/$1.json" 2> "$OUT/$1.err" < /dev/null 9>&-
  note "$1 exit=$?"; sleep 3
}
G1="robot_model:=unitree_g1_29dof spawn_y:=-3.0 legged_policy:=g1_robomimic_locomotion legged_recovery_policy:=g1_get_up"
GO2="robot_model:=unitree_go2 spawn_y:=-4.5 legged_recovery_policy:=go2_get_up"
for n in 1 2 3; do
  for c in true false; do
    G="$G1 mujoco_sticking_contacts:=$c"
    fall g1_sticking_${c}_front_$n 0.76 50 "$G spawn_roll:=0.0 spawn_pitch:=1.5"
    fall g1_sticking_${c}_back_$n 0.76 50 "$G spawn_roll:=0.0 spawn_pitch:=-1.5"
    fall g1_sticking_${c}_side_$n 0.76 50 "$G spawn_roll:=1.5 spawn_pitch:=0.0"
    fall g1_sticking_${c}_push_$n 0.76 50 "$G go2_perturbation_force_n:=800"
  done
  fall go2_back_$n 0.32 40 "$GO2 spawn_roll:=3.0"
  fall go2_push_$n 0.32 40 "$GO2 go2_perturbation_force_n:=800"
done
note ALLDONE
