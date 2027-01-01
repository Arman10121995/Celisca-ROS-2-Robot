#!/bin/bash
# The PyBullet walking round again with rounded clock stamps: same robots, screens, goals and limits as
# r12-pybullet-walking-2027-01-01/run_all.sh, plus the Go2W's screen with its policy named, three times.
E=docs/status/evidence/r12-pybullet-clock-2027-01-01; cd /workspace/molar/ros_ws/bumperbot_ws
OUT=/workspace/molar/robot_lab_runtime/r12-pybullet-clock-20270101; mkdir -p "$OUT/missions" "$OUT/motion"
source /opt/ros/humble/setup.bash; source scripts/ssd_env.sh >/dev/null 2>&1; source install/setup.bash; export ROS_DOMAIN_ID=117
exec 9>/workspace/molar/robot_lab_runtime/physics-qualification.lock; flock 9
note() { echo "$* $(date -Is)" >> "$OUT/progress.txt"; }
stop() { note "$1"; note STOPPED; exit 1; }
colcon build --packages-select robot_lab_pybullet > "$OUT/build.log" 2>&1 9>&- || stop "BUILD FAILED"
source install/setup.bash
/usr/bin/grep -q "return sim_stamp(self._sim_t" "$(python3 -c 'import robot_lab_pybullet.pybullet_spawner as m; print(m.__file__)' 9>&-)" \
  || stop "INSTALLED BRIDGE HAS THE OLD CLOCK"
{ git rev-parse HEAD; git status --short; sha256sum src/robot_lab_pybullet/python/robot_lab_pybullet/*.py \
    src/robot_lab_robots/config/robots.yaml src/robot_lab_bringup/launch/simulated_robot.launch.py; } > "$OUT/missions/revision.txt"
screen() { # output name, robot, mode, speed, launch arguments
  local out=$1 robot=$2 mode=$3 speed=$4; shift 4
  timeout --signal=INT --kill-after=60 900 python3 scripts/legged_motion_screen.py --robot $robot --simulator pybullet --mode $mode \
    --forward $speed --turn 0.8 --output "$OUT/motion/$out" "$@" > "$OUT/motion/$out.txt" 2>&1 < /dev/null 9>&-
  note "motion $out exit=$?"
}
screen unitree_go2 unitree_go2 slam 0.4
screen unitree_a1 unitree_a1 slam 0.4
screen unitree_b2 unitree_b2 slam 0.6
screen unitree_g1_29dof unitree_g1_29dof slam 0.4
for run in 1 2 3; do screen unitree_go2w_run$run unitree_go2w loc 0.4 legged_policy:=go2w_robot_lab; done
mission() { # robot map seed goals
  local name=$1_pybullet_$2_seed$3 base=base body=
  case $1 in unitree_g1_29dof) base=pelvis;; unitree_b2) body="--body 1.10 0.50";; esac
  CHECK_ARGS="--base $base --max-yaw-error-deg 0 --seed $3 $body --goal-a $4 $5 --goal-b $6 $7" \
  EXTRA_BAG_TOPICS="/scan /cmd_vel /odom/ground_truth /terrain_localization/pose /amcl_pose" \
    timeout --signal=INT 1800 scripts/sim_nav_mission.sh pybullet "$1" "$2" "$OUT/missions/$name.json" \
    > "$OUT/missions/$name.txt" 2>&1 < /dev/null 9>&-
  note "$name exit=$?"
}
while read -r robot map seed ax ay bx by; do mission "$robot" "$map" "$seed" "$ax" "$ay" "$bx" "$by"; done < $E/cells.txt
note ALLDONE
