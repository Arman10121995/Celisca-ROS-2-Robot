#!/bin/bash
# The armature round (2026-12-21): build, provision asset_shadow_bench with isaac_joint_armature, tests, then three
# bench cycles per backend with the unchanged grasp.
DIR=$(cd "$(dirname "$0")" && pwd); HERE=/workspace/molar/ros_ws/bumperbot_ws
RUN=/workspace/molar/robot_lab_runtime/r58-shadow-isaac-hold-20261221; mkdir -p "$RUN"
cd "$HERE"; source scripts/ssd_env.sh >/dev/null 2>&1
LOCK=/workspace/molar/robot_lab_runtime/physics-qualification.lock
flock -w 14400 $LOCK bash -c "
  colcon build --packages-select robot_lab_utils robot_lab_isaac > $RUN/build.log 2>&1
  echo build exit=\$? >> $DIR/progress.txt
  source install/setup.bash && python3 scripts/provision_hand_bench.py shadow > $RUN/provision.json 2> $RUN/provision.err
  echo provision exit=\$? >> $DIR/progress.txt
  python3 -m pytest -q -p no:cacheprovider src/robot_lab_utils/test/test_shadow_bench.py src/robot_lab_utils/test/test_leap_bench.py \
    src/robot_lab_bringup/test/test_isaac_joint_armature.py src/robot_lab_bringup/test/test_tiago_source.py \
    src/robot_lab_bringup/test/test_isaac_runtime_names.py src/robot_lab_bringup/test/test_isaac_drive_watchdog.py \
    src/robot_lab_bringup/test/test_backend_assets.py src/robot_lab_bringup/test/test_simulator_backends.py \
    src/robot_lab_bringup/test/test_isaac_policy_pd.py src/robot_lab_bringup/test/test_molar_backend_contract.py > $RUN/pytest.txt 2>&1
  echo pytest exit=\$? >> $DIR/progress.txt"
(git rev-parse HEAD && git diff HEAD) > "$DIR/results/round-worktree.diff"
source install/setup.bash
sha256sum $(python3 -c 'import robot_lab_utils.shadow_bench as m, robot_lab_isaac.isaac_runtime as r, robot_lab_isaac.isaac_spawner as s; print(m.__file__, r.__file__, s.__file__)') \
  > "$DIR/results/round-installed.sha256"
for sim in isaac pybullet; do
  for n in 1 2 3; do "$DIR/run_case.sh" $sim $sim-$n; done
done
echo round done $(date -Is) >> "$DIR/progress.txt"
