#!/bin/bash
# Drive checks for robots whose speed limit is below the default 0.4 m/s command.
HERE=$(cd "$(dirname "$0")/../../../.." && pwd); OUT=$(cd "$(dirname "$0")" && pwd)/drives
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh"
for cell in mujoco:asset_turtlebot3_burger mujoco:asset_turtlebot3_waffle pybullet:asset_hello_stretch3 isaac:asset_hello_stretch3; do
  sim=${cell%%:*}; robot=${cell#*:}
  CHECK_ARGS="--speed-scale 0.45" flock -w 14400 "$LOCK" timeout --signal=INT --kill-after=60 1500 \
    "$HERE/scripts/sim_drive_check.sh" "$sim" "$robot" nav_empty "$OUT/${sim}_$robot.json"
  echo "$sim $robot exit=$?"
done
