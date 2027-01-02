# Rounded clock stamps on MuJoCo and Isaac

Status: measured on 2027-01-02. Every task passes and the stamps are exact; the change stays on both simulators.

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

## Results

All fifteen tasks passed at the first run, so rule 3 was not needed.

| Task | MuJoCo | Isaac |
| --- | --- | --- |
| Bumperbot, open floor with obstacles | goals 0.09 and 0.14 m, stop 0.16 s | 0.11 and 0.05 m, 0.20 s |
| Go2, same floor | 0.12 and 0.01 m, 0.12 s | 0.15 and 0.02 m, 0.12 s |
| B2, same floor | 0.20 and 0.19 m, 0.16 s | 0.14 and 0.21 m, 0.29 s |
| A1, 15° hills | 0.06 and 0.16 m, 0.76 s | 0.13 and 0.05 m, 0.22 s |
| Panda, ten cube placements | 10 of 10 | 10 of 10 |
| Amphibious rover, shore round trip | passed | passed |
| Underwater robot, Tethys vehicle | every phase finished, disarmed after the loss | not part of the round |
| Native octopod | screen finished without an error | not part of the round |

`stamps.py` finds no short stamp in seven of the eight recordings. For Bumperbot on Isaac it reports 22 %, which is a
false alarm: that simulation runs at 60 Hz, where a correct stamp can end in 666667, and the script counts every stamp
above half a millisecond as short. All 4,899 stamps of that recording are whole multiples of 1/60 s, rounded to the
nearest nanosecond.

One run of each kind shows that nothing broke. It does not show an improvement, and the late ticks on Isaac were not
measured again. The missions are not added to the support matrix, because one new run would replace cells that rest on
three or more.

Reports: `missions/`, `arms/`, `marine/`, `native/`; order and times in `progress.txt`. Recordings and logs stay under
`/workspace/molar/robot_lab_runtime/r12-other-clocks-20270101`.
