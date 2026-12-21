#!/bin/bash
# The round (2026-12-21): build, provision asset_shadow_bench, a spawn probe, then three bench cycles per backend.
DIR=$(cd "$(dirname "$0")" && pwd); HERE=/workspace/molar/ros_ws/bumperbot_ws
RUN=/workspace/molar/robot_lab_runtime/r58-shadow-urdf-20261221; mkdir -p "$RUN"
cd "$HERE"; source scripts/ssd_env.sh >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 7200 $LOCK bash -c "
  python3 src/robot_lab_maps/tools/gen_mjcf_worlds.py --map shadow_bench > $RUN/mjcf.log 2>&1
  colcon build --packages-select robot_lab_utils robot_lab_maps robot_lab_bringup robot_lab_registry > $RUN/build.log 2>&1
  echo build exit=\$? >> $DIR/progress.txt
  source install/setup.bash && python3 scripts/provision_hand_bench.py shadow > $RUN/provision.json 2> $RUN/provision.err
  echo provision exit=\$? >> $DIR/progress.txt
  python3 -m pytest -q -p no:cacheprovider src/robot_lab_utils/test/test_shadow_bench.py src/robot_lab_utils/test/test_leap_bench.py \
    src/robot_lab_bringup/test/test_sim_profiles.py src/robot_lab_bringup/test/test_urdf_inertia.py > $RUN/pytest.txt 2>&1
  echo pytest exit=\$? >> $DIR/progress.txt"
(git rev-parse HEAD && git diff HEAD) > "$RUN/round-worktree.diff"
sha256sum "$(source install/setup.bash; python3 -c 'import robot_lab_utils.shadow_bench as m; print(m.__file__)')" \
  src/robot_lab_utils/robot_lab_utils/shadow_bench.py > "$RUN/round-shadow-bench.sha256"
"$DIR/run_spawn_probe.sh" pybullet spawn-pybullet
for sim in pybullet isaac; do
  for n in 1 2 3; do "$DIR/run_case.sh" $sim $sim-$n; done
done
echo round done >> "$DIR/progress.txt"
