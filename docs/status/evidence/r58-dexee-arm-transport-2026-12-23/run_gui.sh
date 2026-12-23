#!/bin/bash
# The DEX-EE block transport from the real window: a full cycle per backend and one Stop during the carry.
cd /workspace/molar/ros_ws/bumperbot_ws; source scripts/ssd_env.sh >/dev/null; source install/setup.bash; export ROS_DOMAIN_ID=117
W=/workspace/molar/robot_lab_runtime/r58-dexee-gui-20261223; L=/workspace/molar/robot_lab_runtime/physics-qualification.lock
one() { flock $L timeout --signal=INT 1500 xvfb-run -a -s "-screen 0 1600x1000x24" python3 scripts/qualify_hand_transport_gui.py --output $W/$1 "${@:2}" > $W/$1.log 2>&1; echo "$1 exit $?" >> $W/progress.txt; }
one pybullet-dexee --robot asset_dexee_ur10e --simulator pybullet
one pybullet-dexee-stop --robot asset_dexee_ur10e --simulator pybullet --stop-at carry
one isaac-dexee --robot asset_dexee_ur10e --simulator isaac
echo GUIDONE >> $W/progress.txt
