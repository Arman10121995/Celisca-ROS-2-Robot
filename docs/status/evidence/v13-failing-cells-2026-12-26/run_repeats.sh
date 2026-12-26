#!/bin/bash
# Repeats of four failing cells after their fixes or, for ANYmal, as they are (predeclared). All runs count.
# office: Bumperbot in simple_office on the redrawn map, seeds 1-6 on Gazebo and seed 1 on the other three.
# crab: the four-wheel-steer car's single goal on Isaac, three times. vacuum: Oomwoo in two CELISCA rooms, three
# times with the deferred paths. anymal: the drive check of the trained policy on Isaac, three times.
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source install/setup.bash
export ROS_DOMAIN_ID=117
R=${OUT:-/workspace/molar/robot_lab_runtime/v13-failing-cells-20261226/repeats}
mkdir -p $R/office $R/crab $R/vacuum $R/anymal
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
git rev-parse HEAD > $R/revision.txt
nice colcon build --packages-select robot_lab_vacuum_cleaning > $R/build.log 2>&1 9>&- || { echo BUILDFAILED; exit 1; }
note() { echo "$1 exit=$2 $(date -Is)" | tee -a $R/progress.txt; }

MAP=src/robot_lab_maps/maps/simple_office
python3 src/robot_lab_maps/tools/generate_occupancy_map.py --world $MAP/worlds/simple_office.world --output-dir $R/map \
  --resolution 0.05 --height 0.04 0.154 0.3 > $R/map.log 2>&1 9>&- < /dev/null
note map $?
# The map under test is the generator's own output; the difference from the committed draft is recorded.
if python3 -c 'import sys, numpy as np; from PIL import Image
a, b = (np.asarray(Image.open(p)) for p in sys.argv[1:]); same = a.shape == b.shape
print("map shape kept", same, "cells that differ from the committed map", int((a != b).sum()) if same else "all"); sys.exit(not same)
' $R/map/*/simple_office.pgm $MAP/maps/map.pgm > $R/map_difference.txt; then
  cp $R/map/*/simple_office.pgm $MAP/maps/map.pgm; cp $R/map/*/simple_office.generation.json $MAP/maps/map.generation.json
  sha256sum $MAP/maps/map.pgm >> $R/revision.txt
  for cell in gazebo:{1..6} mujoco:1 pybullet:1 isaac:1; do
    n=${cell%:*}_bumperbot_simple_office_seed${cell#*:}
    CHECK_ARGS="--seed ${cell#*:}" timeout --signal=INT 1800 scripts/sim_nav_mission.sh ${cell%:*} bumperbot simple_office \
      $R/office/$n.json localization_health:=true 9>&- < /dev/null; note $n $?
  done
else note map_shape_differs_office_skipped 1; fi

for run in 1 2 3; do
  n=crab_isaac_run$run
  CHECK_ARGS="--offset-x 4 --offset-y 3 --goal-yaw-deg 90 --max-position-error .15 --max-yaw-error-deg 5
    --trace-out $R/crab/$n.trace.json --world-file src/robot_lab_maps/maps/nav_obstacle/worlds/nav_obstacle.world
    --robot-radius .34 --min-route-clearance .02 --require-detour" timeout --signal=INT 900 scripts/sim_nav_check.sh \
    isaac four_wheel_steer_car nav_obstacle $R/crab/$n.json steering_mode:=crab spawn_x:=-7 spawn_y:=-7 9>&- < /dev/null
  note $n $?
done

for run in 1 2 3; do
  n=gazebo_celisca_rooms_run$run
  timeout --signal=INT 3900 scripts/sim_vacuum_mission.sh gazebo oomwoo celisca_floor_1_furniture $R/vacuum/$n.json \
    '{"cmd":"start","edge":true,"mode":"rooms","room_points":[[1.721,1.629],[-6.11,3.384]]}' 9>&- < /dev/null
  note $n $?
done

for run in 1 2 3; do
  n=asset_anymal_isaac_run$run
  MODE=loc CHECK_ARGS=--strafe timeout --signal=INT --kill-after=60 1500 scripts/sim_drive_check.sh isaac asset_anymal nav_empty \
    $R/anymal/$n.json allow_experimental_assets:=true \
    legged_policy:=/workspace/molar/robot_lab_runtime/training/anymal_walk_r2/policy > $R/anymal/$n.txt 2>&1 9>&- < /dev/null
  note $n $?
done
echo ALLDONE
