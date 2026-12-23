#!/bin/bash
# Five robots with a source-matched motion controller, three rounds each on the GUI's own input topic, then
# ROS-free command tracking of the two walkers and the soccer robot.
D=$(cd "$(dirname "$0")" && pwd); cd /workspace/molar/ros_ws/bumperbot_ws
source scripts/ssd_env.sh >/dev/null; source install/setup.bash; export ROS_DOMAIN_ID=117
R=/workspace/molar/robot_lab_runtime/r36-native-motion-20261223; mkdir -p $R $D/results
L=/workspace/molar/robot_lab_runtime/physics-qualification.lock
screen() {  # name, script, arguments
  local name=$1 script=$2; shift 2
  flock -w 28800 $L timeout -k 60 900 python3 scripts/$script "$@" --output $R/$name > $R/$name.log 2>&1
  echo "$name exit=$? $(date -Is)" >> $D/progress.txt; cp $R/$name/summary.json $D/results/screen-$name.json
}
for round in 1 2 3; do
  for robot in policy_pnd_adam_lite policy_fourier_n1 controlled_robot_soccer_kit; do
    screen $robot-$round screen_native_counterpart.py --robot $robot
  done
  screen controlled_skydio_x2-$round screen_native_flight.py --robot controlled_skydio_x2 --speed 1.0
  screen controlled_crazyflie_2-$round screen_native_flight.py --robot controlled_crazyflie_2 --speed .3
done
flock -w 28800 $L timeout -k 60 3600 python3 $D/track_native.py /workspace/molar/robot_lab_runtime/external_assets \
  policy_pnd_adam_lite policy_fourier_n1 controlled_robot_soccer_kit > $D/results/tracking.txt 2> $R/tracking.log
echo "tracking exit=$? $(date -Is)" >> $D/progress.txt
echo ALLDONE >> $D/progress.txt
