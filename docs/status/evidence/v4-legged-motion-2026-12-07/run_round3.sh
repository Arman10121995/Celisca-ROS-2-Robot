#!/bin/bash
# V4 follow-up: the first round's commands (forward 0.3, turn 0.5 rad/s; B2 forward 0.5) with the legged
# controller's new yaw-rate trim (legged_policy.YAW_RATE_TRIM, integral gain 2/s) on A1, Go2 and B2.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
RUN=/workspace/molar/robot_lab_runtime/v4-legged-motion-20261207; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 "$LOCK" bash -c "cd $HERE && colcon build --packages-select robot_lab_adapter > $RUN/round3-build.log 2>&1"
echo "build exit=$?" >> "$DIR/progress3.txt"
source "$HERE/install/setup.bash"
cell() { local name=$1-$2-$3; shift 3
  flock -w 14400 "$LOCK" timeout --signal=INT 900 python3 "$HERE/scripts/legged_motion_screen.py" --robot "${name%%-*}" \
    --simulator "$(echo "$name" | cut -d- -f2)" --output "$RUN/$name" "$@" > "$RUN/$name.txt" 2>&1
  echo "$name exit=$?" >> "$DIR/progress3.txt"
  sed 's#/workspace/molar/robot_lab_runtime/#robot_lab_runtime/#g' "$RUN/$name/report.json" > "$DIR/$name.json"
}
for sim in mujoco isaac; do cell unitree_a1 $sim trim; done
for sim in mujoco isaac gazebo; do cell unitree_go2 $sim trim; done
for sim in mujoco isaac; do cell unitree_b2 $sim trim-fwd05 --forward 0.5; done
echo ALLDONE >> "$DIR/progress3.txt"
