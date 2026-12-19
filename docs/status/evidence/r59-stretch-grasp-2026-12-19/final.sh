#!/bin/bash
# Final-identity repeats: side-reach pick 3+3, then GUI checks (presets, side-reach pick, mobile fetch) per backend.
cd /workspace/molar/robot_lab_runtime/stretch-grasp-20261219
./queue.sh isaac-1 isaac-2 isaac-3 pybullet-1 pybullet-2 pybullet-3
cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash
export ROS_DOMAIN_ID=117
R=/workspace/molar/robot_lab_runtime/stretch-grasp-20261219/checks
mkdir -p $R
L=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for sim in pybullet isaac; do
  flock -w 3600 $L timeout 900 xvfb-run -a python3 scripts/qualify_urdf_arm_gui.py --robot asset_hello_stretch3 --simulator $sim --map nav_empty --output $R/$sim-arm-gui > $R/$sim-arm-gui.log 2>&1
  flock -w 3600 $L timeout 900 xvfb-run -a python3 scripts/qualify_urdf_arm_gui.py --robot asset_hello_stretch3 --simulator $sim --map nav_empty --gripper-presets --output $R/$sim-gripper > $R/$sim-gripper.log 2>&1
  flock -w 3600 $L timeout 1200 xvfb-run -a python3 scripts/qualify_urdf_arm_gui.py --robot asset_hello_stretch3 --simulator $sim --map stretch_side_reach --pick-place pickup_cube place_table --output $R/$sim-gui-pick > $R/$sim-gui-pick.log 2>&1
  flock -w 3600 $L timeout 1500 xvfb-run -a python3 scripts/qualify_urdf_arm_gui.py --robot asset_hello_stretch3 --simulator $sim --map mobile_fetch_lab --pick-place fetch_block drop_table --task-timeout 900 --output $R/$sim-gui-fetch > $R/$sim-gui-fetch.log 2>&1
  flock -w 3600 $L timeout 900 scripts/sim_drive_check.sh $sim asset_hello_stretch3 nav_empty $R/$sim-drive.json
done
echo done > $R/finished
