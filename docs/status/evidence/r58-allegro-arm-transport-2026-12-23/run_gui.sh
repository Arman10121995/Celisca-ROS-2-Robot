#!/bin/bash
# Build the GUI package, then the block transport from the real window: full cycles and one Stop during the carry.
cd /workspace/molar/ros_ws/bumperbot_ws; source scripts/ssd_env.sh >/dev/null; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r58-transport-gui-20261223; L=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock $L colcon build --packages-select robot_lab_gui > $W/build.log 2>&1; echo "build $?" >> $W/progress.txt
source install/setup.bash
one() { flock $L timeout --signal=INT 1500 xvfb-run -a -s "-screen 0 1600x1000x24" python3 scripts/qualify_hand_transport_gui.py --output $W/$1 "${@:2}" > $W/$1.log 2>&1; echo "$1 exit $?" >> $W/progress.txt; }
one pybullet-allegro --robot asset_allegro_fer --simulator pybullet
one pybullet-allegro-stop --robot asset_allegro_fer --simulator pybullet --stop-at carry
one isaac-allegro --robot asset_allegro_fer --simulator isaac
one pybullet-leap --robot asset_leap_fer --simulator pybullet
one pybullet-shadow --robot asset_shadow_ur10e --simulator pybullet
echo GUIDONE >> $W/progress.txt
