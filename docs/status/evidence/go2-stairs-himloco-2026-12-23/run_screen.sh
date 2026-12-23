#!/bin/bash
# The vendor HIMLoco policy on the 10 cm and 18 cm stairs, one run per speed.
D=$(cd "$(dirname "$0")" && pwd)
for v in 0.4 0.6 0.8; do
  "$D/run_case.sh" low-$v terrain_stairs_low 0.10 $v go2_himloco
  "$D/run_case.sh" high-$v terrain_stairs_flight 0.18 $v go2_himloco
done
