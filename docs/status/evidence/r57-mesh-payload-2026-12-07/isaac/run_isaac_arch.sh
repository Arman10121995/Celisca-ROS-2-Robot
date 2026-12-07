#!/bin/bash
HERE=/workspace/molar/ros_ws/bumperbot_ws; R=/workspace/molar/robot_lab_runtime/r57-mesh-payload-20261207
export ROS_DOMAIN_ID=117; source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
flock -w 7200 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 1200 xvfb-run -a -s "-screen 0 1920x1080x24" \
  python3 "$HERE/scripts/qualify_urdf_arm_gui.py" --robot asset_franka_panda_panda --simulator isaac \
  --map arm_pick_place_compound_arch --mode display --experimental --pick-place pickup_stepped_arch place_table \
  --output "$R/isaac-arch${RUN:-1}" > "$R/isaac-arch${RUN:-1}-run.log" 2>&1
echo "EXIT $?" >> "$R/isaac-arch${RUN:-1}-run.log"
