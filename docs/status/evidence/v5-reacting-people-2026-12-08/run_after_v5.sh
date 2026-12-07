#!/bin/bash
# Second reacting-people round after the world fix (the first world's XML comment held a double hyphen); waits for the
# V5 Isaac flight round, then runs run_round.sh (its map build picks up the fixed world).
HERE=/workspace/molar/ros_ws/bumperbot_ws; DIR=$(cd "$(dirname "$0")" && pwd)
until grep -q ALLDONE "$HERE/docs/status/evidence/v5-isaac-flight-2026-12-08/progress.txt" 2>/dev/null; do sleep 30; done
bash "$DIR/run_round.sh"
