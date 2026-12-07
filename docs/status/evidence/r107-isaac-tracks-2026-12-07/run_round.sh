#!/bin/bash
# R10.7 tracked vehicle on Isaac (PhysX surface velocity on the track links): the 2026-11-21 MuJoCo/PyBullet
# protocol (track_probe forward/turn/reverse, operator loss, SLAM coverage, Nav2 goal on nav_obstacle), then the
# V9 terrain lines on generated_hills.
HERE=/workspace/molar/ros_ws/bumperbot_ws; P=$HERE/docs/status/evidence/r107-tracks-backends-2026-11-21
RUN=/workspace/molar/robot_lab_runtime/r107-isaac-tracks-20261207; DIR=$(cd "$(dirname "$0")" && pwd)
export ROS_DOMAIN_ID=117 LAB_EXTENSION_RUN=$RUN; source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
step() { # name, command...
  local name=$1; shift
  flock -w 7200 "$LOCK" timeout --signal=INT 2400 "$@" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress.txt"
}
step probe python3 "$P/track_probe.py" isaac "$RUN/probe"
step loss python3 "$P/tracked_loss_probe.py" isaac
step slam python3 "$P/tracked_slam_probe.py" isaac
step nav1 python3 "$P/tracked_nav_probe.py" isaac nav_obstacle -3 -4
step nav2 python3 "$P/tracked_nav_probe.py" isaac nav_obstacle -3 -4
step terrain python3 "$HERE/scripts/terrain_drive_probe.py" --terrain generated_hills --robot lab_tracked --simulators isaac \
  --headings 0,90,225,315 --distance 8 --cmd-topic /key_vel --output "$RUN/terrain"
echo ALLDONE >> "$DIR/progress.txt"
