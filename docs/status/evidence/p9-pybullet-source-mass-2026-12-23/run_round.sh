#!/bin/bash
# P9: drive, arm and gait checks on PyBullet with Bullet's own masses (before) and the source masses (after).
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/p9-source-mass-20261223; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
cell() { local name=$1 which=$2; shift 2
  local path=$PYTHONPATH; [ "$which" = before ] && path=$DIR/bullet_mass:$PYTHONPATH
  PYTHONPATH=$path flock -w 14400 "$LOCK" timeout --signal=INT --kill-after=60 1500 "$@" > "$RUN/$name-$which.txt" 2>&1
  echo "$name-$which exit=$?" >> "$RUN/progress.txt"
}
drive() { local robot=$1 which=$2; shift 2
  CHECK_ARGS="$*" cell "$robot" "$which" "$HERE/scripts/sim_drive_check.sh" pybullet "$robot" nav_empty "$RUN/$robot-$which.json"
}
arm() { cell "$1-screen" "$2" python3 "$HERE/scripts/run_with_launch.py" --log "$RUN/$1-screen-$2.launch.log" \
  --launch "simulator:=pybullet robot_model:=$1 mode:=display map_name:=nav_empty gui:=false start_rviz:=false" \
  -- python3 "$HERE/scripts/screen_urdf_arm.py"
}
pick() { cell panda-pick "$1" python3 "$HERE/scripts/run_with_launch.py" --log "$RUN/panda-pick-$1.launch.log" \
  --launch "simulator:=pybullet robot_model:=asset_franka_panda_panda mode:=display map_name:=arm_pick_place_lab gui:=false start_rviz:=false" \
  -- python3 "$HERE/scripts/arm_pick_place_check.py" --object pickup_cube --support place_table
}
gait() { cell "$1-gait" "$2" python3 "$HERE/scripts/qualify_gait_saved_map.py" --robots "$1" --simulator pybullet \
  --timeout 600 --output "$RUN/$1-gait-$2"; }
[ "${1:-}" = lib ] && return 0
for which in before after; do
  for robot in bumperbot oomwoo labbot ackermann_car rear_steer_car anti_ackermann_car four_wheel_steer_car \
               lab_tracked lab_tracked_articulated asset_turtlebot4_standard asset_turtlebot4_lite asset_fetch; do
    drive $robot $which
  done
  drive mecanum_car $which --strafe
  for robot in asset_ur5_ur5_gripper asset_ur10_ur10_robot asset_yumi asset_kinova asset_franka_panda_panda; do arm $robot $which; done
  pick $which
  for robot in hexapod_ros2 lab_octopod lab_centipede; do gait $robot $which; done
done
echo ALLDONE >> "$RUN/progress.txt"
