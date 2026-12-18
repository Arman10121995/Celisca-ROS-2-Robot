#!/bin/bash
# Record leg odometry inputs on generated_hills straight lines (Go2, Isaac) for offline replay.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=robot_lab_runtime/v4-terrain-nav-20261218/odom
export ROS_DOMAIN_ID=117; source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
rec() { # name robot sim flat-args...
  local name=$1 robot=$2 sim=$3; shift 3
  rm -rf "$RUN/$name.bag"
  ros2 bag record -o "$RUN/$name.bag" /joint_states /imu/out /leg_odometry /odometry/filtered /odom/ground_truth > "$RUN/$name.bag.log" 2>&1 &
  local BAG=$!
  timeout --signal=INT 3000 python3 "$HERE/scripts/terrain_drive_probe.py" --terrain generated_hills --robot "$robot" --mode slam \
    --simulators "$sim" --distance 8 --output "$RUN/$name" "$@" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$RUN/progress.txt"
  kill -INT $BAG; wait $BAG
}
exec 9>robot_lab_runtime/physics-qualification.lock; flock -w 14400 9
rec go2_isaac_hills unitree_go2 isaac --headings 0,90
rec go2_isaac_flat unitree_go2 isaac --flat nav_empty --headings 0 --distance 5
echo ALLDONE >> "$RUN/progress.txt"
