#!/bin/bash
# V9 walking on generated_hills: the terrain-drive protocol (scripts/terrain_drive_probe.py, straight 8 m from the
# spawn pad on headings 0, 90, 225, 315 at 0.3 m/s; 5 m flat on nav_empty) for the legged policy robots, in
# mode:=slam (their policies walk in loc/slam), on the backends where they walk.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v9-terrain-walk-20261207
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
cell() { # robot sim
  local robot=$1 sim=$2 out="$RUN/$1"
  flock -w 7200 "$LOCK" timeout --signal=INT 3600 python3 "$HERE/scripts/terrain_drive_probe.py" --terrain generated_hills \
    --robot "$robot" --mode slam --simulators "$sim" --headings "${HEADINGS:-0,90,225,315}" --distance 8 --output "$out" > "$out-$sim.txt" 2>&1
  echo "$robot $sim terrain exit=$?" >> "$DIR/progress.txt"
  flock -w 7200 "$LOCK" timeout --signal=INT 1200 python3 "$HERE/scripts/terrain_drive_probe.py" --terrain generated_hills \
    --flat nav_empty --robot "$robot" --mode slam --simulators "$sim" --headings 0 --distance 5 --output "$out" >> "$out-$sim.txt" 2>&1
  echo "$robot $sim flat exit=$?" >> "$DIR/progress.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$out/report.json" > "$DIR/$robot.json"
}
cell unitree_a1 mujoco; cell unitree_a1 isaac
cell unitree_go2 mujoco; cell unitree_go2 isaac; cell unitree_go2 gazebo
cell unitree_g1_29dof mujoco; cell unitree_g1_29dof isaac
echo ALLDONE >> "$DIR/progress.txt"
