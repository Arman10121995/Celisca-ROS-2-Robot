#!/bin/bash
# R10.6: why the centipede turns right too slowly on 40 mm relief: the direction, or the ground it reached?
# Diagnosis on MuJoCo with the turns in other orders; these runs count towards no verdict.
HERE=/workspace/molar/ros_ws/bumperbot_ws; E=$(dirname "$(realpath "$0")")
RUN=${OUT:-/workspace/molar/robot_lab_runtime/r106-gait-turn-order-20261231}; mkdir -p "$RUN"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source /opt/ros/humble/setup.bash; source "$HERE/install/setup.bash"
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
{ git -C "$HERE" rev-parse HEAD; git -C "$HERE" status --short; } > "$RUN/revision.txt"
walk() { local name=$1 order=$2
  # 9>&-: a leftover process must not keep the lock.
  GAIT_SPEED=.033 GAIT_YAW=.035 GAIT_SEAT=1 GAIT_WALL_BUDGET=900 GAIT_ORDER=$order timeout --signal=INT --kill-after=60 1000 \
    python3 "$E/terrain_probe.py" lab_centipede mujoco gait_rough_relief "$RUN/$name" > "$RUN/$name.txt" 2>&1 9>&-
  echo "$name exit=$? $(date -Is)" | tee -a "$RUN/progress.txt"; sleep 5
}
walk right_first "forward right left"
walk left_right_twice "forward left right right left"
walk turns_only "right left right"
echo ALLDONE | tee -a "$RUN/progress.txt"
