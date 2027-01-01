# Rounded clock stamps on MuJoCo and Isaac

Status: prepared, queued. No results yet.

MuJoCo and Isaac build a clock stamp as `int((t - int(t)) * 1e9)`, which cuts the last nanosecond off about a third of
the stamps. PyBullet had the same fault and was [corrected first](../r12-pybullet-clock-2027-01-01/README.md), because
there it made the walking policies skip ticks. On MuJoCo no tick was skipped, and on Isaac a tick came 5 ms late in
about a third of the periods. [other-bridges.patch](other-bridges.patch) uses the same rounding function in both
bridges, in MuJoCo's native model display and arm control, and in the two underwater plants.

## The round

`run_all.sh` applies the patch, builds and runs one task of each kind that reads these stamps:

- eight navigation missions: Bumperbot, Go2, B2 and A1 on each simulator, at goals used before (`cells.txt`);
- the Panda's repeated cube placement on each simulator;
- the amphibious rover's shore round trip on each simulator;
- the underwater robot, the Tethys vehicle and the native octopod on MuJoCo.

Rules, fixed before the round:

1. A navigation mission passes if the mission script accepts it, both goals are reached within 0.25 m of the true pose
   and the robot stops in under 1.0 s. The other tasks pass by their own script's verdict. The two underwater probes
   pass if every phase finishes and the robot is disarmed after the operator is lost.
2. The stamps are correct if `stamps.py` of the PyBullet round finds none 1 ns short in the eight mission recordings.
3. A task that fails is repeated three times with the patch and three times without it. The patch stays on a simulator
   unless a task there passes less often with it. One run of each kind can show that something broke, not that
   anything improved.
4. No setting changes between tasks and every run counts.
