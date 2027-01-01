#!/bin/bash
# Installs the per-robot setting (per_robot.patch) and checks it: launch and contact tests, then the G1's get-up three times.
E=docs/status/evidence/r12-mujoco-foot-creep-2026-12-31; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-mujoco-foot-creep-20261231/per_robot; mkdir -p "$OUT"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
git apply $E/per_robot.patch || { note "PATCH FAILED"; exit 1; }
colcon build --packages-select robot_lab_mujoco > "$OUT/build.log" 2>&1 9>&- || { note "BUILD FAILED"; exit 1; }
{ git rev-parse HEAD; git status --short; } > "$OUT/revision.txt"
PYTHONPATH=$PYTHONPATH:/home/molar1/bumperbot_ws/.venv/lib/python3.10/site-packages PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1 \
  python3 -m pytest -q -p no:cacheprovider src/robot_lab_mujoco/test/test_sticking_contacts.py \
  src/robot_lab_bringup/test/test_isaac_policy_pd.py src/robot_lab_bringup/test/test_legged_navigation_launch.py > "$OUT/tests.txt" 2>&1 9>&-
note "tests exit=$?"
for n in 1 2 3; do
  timeout --signal=INT 900 python3 scripts/run_with_launch.py --log "$OUT/get_up_g1_run$n.launch.log" --warmup 3 --launch \
    "robot_model:=unitree_g1_29dof simulator:=mujoco mode:=loc map_name:=nav_empty spawn_y:=-3.0 spawn_roll:=0.0 spawn_pitch:=1.5 legged_policy:=g1_robomimic_locomotion legged_recovery_policy:=g1_get_up" \
    -- python3 scripts/screen_get_up.py --stand-height 0.76 --seconds 50 --drive 0.3 --out "$OUT/get_up_g1_run$n.trace.json" \
    > "$OUT/get_up_g1_run$n.json" 2> "$OUT/get_up_g1_run$n.err" < /dev/null 9>&-
  note "get_up g1 run$n exit=$?"
done
note ALLDONE
