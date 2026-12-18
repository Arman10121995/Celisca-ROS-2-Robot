#!/bin/bash
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=robot_lab_runtime/v4-terrain-nav-20261218/g1diag
export ROS_DOMAIN_ID=117; source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
exec 9>robot_lab_runtime/physics-qualification.lock; flock -w 14400 9
rm -rf "$RUN/loc.bag"
ros2 bag record -o "$RUN/loc.bag" /odom/ground_truth /imu/out /scan_raw /scan /tf /tf_static /joint_states /scan /terrain_localization/pose > "$RUN/bag.log" 2>&1 &
BAG=$!
timeout --signal=INT 1500 python3 "$HERE/scripts/terrain_drive_probe.py" --terrain generated_hills --robot unitree_g1_29dof --mode loc \
  --simulators mujoco --headings 0 --distance 8 --output "$RUN/loc" > "$RUN/loc.txt" 2>&1
echo "loc exit=$?" >> "$RUN/done.txt"; kill -INT $BAG; wait $BAG; echo ALLDONE >> "$RUN/done.txt"
