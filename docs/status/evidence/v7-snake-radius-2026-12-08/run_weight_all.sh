#!/bin/bash
# The load-weighted round: odometry scale probes (TAG=weighted), then run_weight.sh.
DIR=$(cd "$(dirname "$0")" && pwd)
TAG=weighted bash "$DIR/run_scale.sh"
bash "$DIR/run_weight.sh"
