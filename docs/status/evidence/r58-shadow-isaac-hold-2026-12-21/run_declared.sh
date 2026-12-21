#!/bin/bash
# After the round: rebuild robot_lab_utils with the declared Isaac grasp (shadow_bench.grasp_stages), test it, and run
# three Isaac cycles with it through the December 20 cycle_candidate.py --simulator isaac and the unchanged
# December 17 hand_cycle.py. The contract, and so the provisioned identity, does not change.
DIR=$(cd "$(dirname "$0")" && pwd); HERE=/workspace/molar/ros_ws/bumperbot_ws
RUN=/workspace/molar/robot_lab_runtime/r58-shadow-isaac-hold-20261221; export ROS_DOMAIN_ID=117
until grep -q "round done" "$DIR/progress.txt" 2>/dev/null; do sleep 20; done
cd "$HERE"; source scripts/ssd_env.sh >/dev/null 2>&1
flock -w 14400 /workspace/molar/robot_lab_runtime/physics-qualification.lock bash -c "
  colcon build --packages-select robot_lab_utils > $RUN/build-declared.log 2>&1; echo build-declared exit=\$? >> $DIR/progress.txt
  source install/setup.bash && python3 -m pytest -q -p no:cacheprovider src/robot_lab_utils/test/test_shadow_bench.py > $RUN/pytest-declared.txt 2>&1
  echo pytest-declared exit=\$? >> $DIR/progress.txt"
source install/setup.bash
sha256sum $(python3 -c 'import robot_lab_utils.shadow_bench as m; print(m.__file__)') src/robot_lab_utils/robot_lab_utils/shadow_bench.py \
  > "$DIR/results/declared-shadow-bench.sha256"
for n in 1 2 3; do
  flock -w 14400 /workspace/molar/robot_lab_runtime/physics-qualification.lock timeout --signal=INT 900 python3 "$HERE/scripts/run_with_launch.py" \
    --log "$RUN/declared-isaac-$n-launch.log" --warmup 30 \
    --launch "robot_model:=asset_shadow_bench simulator:=isaac mode:=display map_name:=shadow_bench" -- \
    python3 "$HERE/docs/status/evidence/r58-isaac-self-collision-2026-12-20/cycle_candidate.py" --module shadow_bench --simulator isaac \
    > "$DIR/results/declared-isaac-$n.json" 2> "$RUN/declared-isaac-$n.err"
  echo "declared-isaac-$n exit=$? $(date -Is)" >> "$DIR/progress.txt"
done
echo declared done $(date -Is) >> "$DIR/progress.txt"
