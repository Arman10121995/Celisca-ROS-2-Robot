#!/bin/bash
# One cycle at the source mass: run_case.sh <leap_bench|allegro_bench|allegro_fer> <simulator> <tag>. The benches close
# the installed grasp for the simulator (grasp_stages) through the December 20 cycle_candidate.py and the December 17
# hand_cycle.py; the arm runs scripts/hand_transport_cycle.py.
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd); E=$HERE/docs/status/evidence
RUN=/workspace/molar/robot_lab_runtime/r58-hand-source-mass-20261223; mkdir -p "$RUN" "$DIR/results"; export ROS_DOMAIN_ID=117
source "$HERE/scripts/ssd_env.sh" >/dev/null 2>&1; source "$HERE/install/setup.bash"
DESC=$(ls -t /workspace/molar/robot_lab_runtime/external_assets/models/asset_$1/*/robot.urdf | head -1); MAP=$1
case $1 in
  leap_bench|allegro_bench) CYCLE=("$E/r58-isaac-self-collision-2026-12-20/cycle_candidate.py" --module $1 --simulator $2);;
  allegro_fer) MAP=allegro_fer_transport; CYCLE=("$HERE/scripts/hand_transport_cycle.py" allegro_bench --simulator $2 --description "$DESC");;
esac
flock -w 28800 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 1200 python3 "$HERE/scripts/run_with_launch.py" \
  --log "$RUN/$3-launch.log" --warmup ${WARMUP:-30} \
  --launch "robot_model:=asset_$1 simulator:=$2 mode:=display map_name:=$MAP" -- \
  python3 "${CYCLE[@]}" > "$DIR/results/$3.json" 2> "$RUN/$3.err"
echo "$3 exit=$? description=$(basename $(dirname $DESC) | cut -c1-8) $(grep -ao 'Imported source robot mass: [0-9.]*' "$RUN/$3-launch.log" | tail -1) $(date -Is)" >> "$DIR/progress.txt"
