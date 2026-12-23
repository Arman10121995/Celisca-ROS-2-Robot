#!/bin/bash
# go2_rl_lab's MoE-CTS policy on the 10 cm and 18 cm stairs, one run per speed.
D=$(cd "$(dirname "$0")" && pwd)
P=${1:-/workspace/molar/robot_lab_runtime/go2-rl-lab-policy/go2_moe_cts}
for v in 0.4 0.6 0.8; do
  "$D/run_case.sh" low-$v terrain_stairs_low 0.10 $v "$P"
  "$D/run_case.sh" high-$v terrain_stairs_flight 0.18 $v "$P"
done
