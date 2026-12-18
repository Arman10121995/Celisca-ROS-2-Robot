#!/bin/bash
export ROS_DOMAIN_ID=117
CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed 1" EXTRA_BAG_TOPICS="/scan /cmd_vel /odom" flock -w 14400 robot_lab_runtime/physics-qualification.lock   timeout --signal=INT 1800 /workspace/molar/ros_ws/bumperbot_ws/scripts/sim_nav_mission.sh isaac unitree_go2 generated_hills robot_lab_runtime/v4-terrain-nav-20261218/probe/go2_isaac_seed1.json > robot_lab_runtime/v4-terrain-nav-20261218/probe/go2_isaac_seed1.txt 2>&1
echo "exit=$?" >> robot_lab_runtime/v4-terrain-nav-20261218/probe/done.txt
