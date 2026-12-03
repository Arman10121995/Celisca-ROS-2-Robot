#!/bin/bash
# V4 confirmation with the committed tree (Nav2 BackUp 0.3 m at 0.25 m/s, else DriveOnHeading 0.3 m, else wait):
# Go2 on Gazebo and B2 on MuJoCo (both forward_arc there), the 11-22 legged mission, seeds 1-3.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v4-escape-recovery-20261203/backup-tree
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
for seed in 1 2 3; do for cell in "gazebo unitree_go2" "mujoco unitree_b2"; do set -- $cell
  out="$RUN/${1}_${2}_seed${seed}_nav_obstacle.json"
  [ -s "$out" ] || CHECK_ARGS="--base base --max-yaw-error-deg 0 --seed $seed" flock -w 3600 "$LOCK" \
    timeout --signal=INT 1800 "$HERE/scripts/sim_nav_mission.sh" "$1" "$2" nav_obstacle "$out" > "$out.run.log" 2>&1
  echo "$1 $2 seed$seed exit=$?" >> "$DIR/progress-backup-tree.txt"; sleep 3
done; done
echo ALLDONE >> "$DIR/progress-backup-tree.txt"
