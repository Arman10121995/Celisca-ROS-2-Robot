#!/usr/bin/env bash
# V13 receipt: documented-command check and experiment-manifest tests at the committed revision.
# Run from the workspace root after committing; holds the physics lock for the tests.
set -euo pipefail
cd "$(dirname "$0")/../../../.."
OUT=docs/status/evidence/v13-commands-manifests-2026-12-19
source scripts/ssd_env.sh >/dev/null
export ROS_DOMAIN_ID=117 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1
python3 scripts/check_documented_commands.py --output "$OUT/documented-commands.json" | tee "$OUT/documented-commands.txt" || true
env -u AMENT_PREFIX_PATH python3 scripts/check_documented_commands.py --output "$OUT/documented-commands-unsourced.json" \
    > "$OUT/documented-commands-unsourced.txt" || true
flock -w 5400 /workspace/molar/robot_lab_runtime/physics-qualification.lock \
    env PYTHONPATH=src/robot_lab/robot_lab_benchmark:src/robot_lab_gui:${PYTHONPATH:-} timeout 300 xvfb-run -a \
    python3 -m pytest -q -p no:cacheprovider scripts/test_check_documented_commands.py \
    src/robot_lab/robot_lab_benchmark/test/test_replay_manifest.py \
    src/robot_lab_gui/test/test_experiment_queue_manifest.py \
    src/robot_lab/robot_lab_benchmark/test/test_coordinator_seed_and_reset.py 2>&1 | tail -5 | tee "$OUT/tests.txt"
# Real recorded runs (2026-11-20 gait saved-map round) as one replay manifest; nothing is launched.
PYTHONPATH=src/robot_lab/robot_lab_benchmark:${PYTHONPATH:-} python3 -m robot_lab_benchmark.concurrent_runner \
    /workspace/molar/robot_lab_runtime/gait-saved-map-obstacle-20261120/runs \
    --write-manifest "$OUT/replay-gait-saved-map-20261120.json" | tee "$OUT/replay-manifest.txt"
