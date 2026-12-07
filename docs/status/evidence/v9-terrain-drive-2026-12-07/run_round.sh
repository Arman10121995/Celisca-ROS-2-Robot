#!/bin/bash
# V9 terrain contact: drive straight across generated_hills from the spawn pad (headings 0, 90, 225, 315)
# and 5 m on flat nav_empty (its wall is ~6 m from the spawn), per robot and simulator (scripts/terrain_drive_probe.py).
# CMD=/key_vel for lab_tracked: tracked_control drives from /cmd_vel only with navigation:=true.
HERE=/workspace/molar/ros_ws/bumperbot_ws; RUN=/workspace/molar/robot_lab_runtime/v9-terrain-drive-20261207
DIR=$(cd "$(dirname "$0")" && pwd); mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
for robot in ${ROBOTS:-bumperbot labbot lab_tracked ackermann_car}; do
  for sim in ${SIMS:-gazebo mujoco pybullet isaac}; do
    out="$RUN/$robot"
    flock -w 7200 "$LOCK" timeout --signal=INT 3600 python3 "$HERE/scripts/terrain_drive_probe.py" --terrain generated_hills \
      --robot "$robot" --simulators "$sim" --headings "${HEADINGS:-0,90,225,315}" --distance 8 --cmd-topic "${CMD:-/cmd_vel}" --output "$out" > "$out-$sim.txt" 2>&1
    echo "$robot $sim terrain exit=$?" >> "$DIR/progress.txt"
    flock -w 7200 "$LOCK" timeout --signal=INT 1200 python3 "$HERE/scripts/terrain_drive_probe.py" --terrain generated_hills \
      --flat nav_empty --robot "$robot" --simulators "$sim" --headings 0 --distance 5 --cmd-topic "${CMD:-/cmd_vel}" --output "$out" >> "$out-$sim.txt" 2>&1
    echo "$robot $sim flat exit=$?" >> "$DIR/progress.txt"
    sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$out/report.json" > "$DIR/$robot.json"
  done
done
echo ALLDONE >> "$DIR/progress.txt"
