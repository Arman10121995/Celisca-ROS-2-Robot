#!/bin/bash
# The G1 pushed over beside obstacles with the present hand-over and with get_up.patch, then the Go2 on its back.
E=docs/status/evidence/r52-get-up-obstacles-2027-01-02; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r52-get-up-obstacles-20270102; mkdir -p "$OUT"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
export PYTHONPATH=$PYTHONPATH:/home/molar1/bumperbot_ws/.venv/lib/python3.10/site-packages
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
[ -z "$(git status --short src/robot_lab_adapter)" ] || { note "ADAPTER SOURCES CHANGED"; exit 1; }
build() {  # name
  colcon build --packages-select robot_lab_adapter > "$OUT/build-$1.log" 2>&1 9>&- || { note "BUILD FAILED"; exit 1; }
  grep -c "pose_first" install/robot_lab_adapter/share/robot_lab_adapter/policies/rl_sar/g1_get_up/source.json > "$OUT/installed-$1.txt"
  { git rev-parse HEAD; git status --short src; } > "$OUT/revision-$1.txt"
}
fall() {  # tag, simulator, height, place, launch arguments
  local map=nav_obstacle at= world=
  case $4 in
    open) map=nav_empty at="spawn_x:=0.0 spawn_y:=-3.0";;
    wall) at="spawn_x:=$X spawn_y:=-3.0";;
    corner) at="spawn_x:=$X spawn_y:=$X";;
    block) at="spawn_x:=$(python3 -c "print(round($X-6.5,2))") spawn_y:=2.5";;
    stairs) map=terrain_stairs at="spawn_x:=-5.5 spawn_y:=-4.0 spawn_ground_z:=0.36"
            world="--world src/robot_lab_maps/mjcf/terrain_stairs.xml";;
    slope) map=generated_hills_legged at="spawn_x:=-5.93 spawn_y:=-3.5 spawn_ground_z:=0.825"
           world="--world /workspace/molar/robot_lab_runtime/terrain/generated_hills_legged/mjcf/generated_hills_legged.xml";;
  esac
  timeout --signal=INT 900 python3 scripts/run_with_launch.py --log "$OUT/$1.launch.log" --warmup 3 --launch \
    "simulator:=$2 mode:=loc map_name:=$map $at $5" \
    -- python3 scripts/screen_get_up.py --stand-height $3 --seconds 60 $world --out "$OUT/$1.trace.json" \
    > "$OUT/$1.json" 2> "$OUT/$1.err" < /dev/null 9>&-
  note "$1 exit=$?"; sleep 3
}
g1_falls() {  # hand-over
  X=7.9     # 0.6 m from the wall at x = 8.5; the push goes along +x, towards it and up the stairs
  for sim in mujoco isaac; do for yaw in 0.0 1.57 3.14; do for place in wall corner block stairs; do
    fall g1_$1_${sim}_${place}_yaw$yaw $sim 0.76 $place "robot_model:=unitree_g1_29dof spawn_yaw:=$yaw \
      legged_policy:=g1_robomimic_locomotion legged_recovery_policy:=g1_get_up go2_perturbation_force_n:=800 \
      go2_perturbation_axis:=0 go2_perturbation_start_s:=10 go2_perturbation_duration_s:=0.2"
  done; done; done
}
build present; g1_falls present
git apply $E/get_up.patch || { note "PATCH FAILED"; exit 1; }
build changed
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONDONTWRITEBYTECODE=1 python3 -m pytest -q -p no:cacheprovider \
  src/robot_lab_adapter/test/test_r5_2_legged_policy.py > "$OUT/tests.txt" 2>&1 9>&-; note "tests exit=$?"
g1_falls changed
X=8.05      # the Go2 starts on its back, its nose 0.1 m from the wall
for sim in mujoco isaac gazebo; do for place in open wall corner block stairs slope; do
  fall go2_${sim}_$place $sim 0.32 $place "robot_model:=unitree_go2 legged_recovery_policy:=go2_get_up spawn_roll:=3.0"
done; done
note ALLDONE
