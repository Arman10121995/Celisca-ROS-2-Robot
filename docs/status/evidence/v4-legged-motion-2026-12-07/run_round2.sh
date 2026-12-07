#!/bin/bash
# V4 follow-up: B2 at forward 0.5 m/s (its navigation floor is 0.4 m/s, the first round used 0.3) and A1/Go2 at a
# 1.0 rad/s turn in place (0.5 rad/s gave 0.05-0.33 of the command), same screen otherwise.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v4-legged-motion-20261207; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
cell() { local name=$1-$2-$3; shift 3
  flock -w 14400 "$LOCK" timeout --signal=INT 900 python3 "$HERE/scripts/legged_motion_screen.py" --robot "${name%%-*}" \
    --simulator "$(echo "$name" | cut -d- -f2)" --output "$RUN/$name" "$@" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress2.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/$name/report.json" > "$DIR/$name.json"
}
for sim in mujoco isaac; do cell unitree_b2 $sim fwd05 --forward 0.5; done
for sim in mujoco isaac; do cell unitree_a1 $sim turn10 --turn 1.0; done
for sim in mujoco isaac gazebo; do cell unitree_go2 $sim turn10 --turn 1.0; done
echo ALLDONE >> "$DIR/progress2.txt"
