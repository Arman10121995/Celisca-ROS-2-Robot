#!/bin/bash
# The 18 cm flight for one policy: run_flight.sh <policy> [tag prefix]. The screen's high-* rows asked for
# terrain_stairs_flight in loc mode, which needs a 2D map that world does not have, so none of them launched.
D=$(cd "$(dirname "$0")" && pwd)
for v in 0.4 0.6 0.8; do "$D/run_case.sh" ${2:-}flight-$v terrain_stairs 0.18 $v "$1"; done
