#!/bin/bash
# usage: queue.sh <round> [robot:simulator ...]
round=$1; shift
for case in ${@:-asset_hello_stretch3:pybullet asset_hello_stretch3:isaac asset_pal_tiago:mujoco asset_pal_tiago:pybullet asset_pal_tiago:isaac}; do
  bash "$(dirname "$0")/run_case.sh" "${case%%:*}" "${case##*:}" "$round"
done
