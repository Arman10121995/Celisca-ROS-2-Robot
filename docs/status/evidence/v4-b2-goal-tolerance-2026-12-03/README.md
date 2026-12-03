# V4: B2 stops closer to its goals (December 3, 2026)

**Status: implemented, experimental. B2 on MuJoCo passed 3/3 with a 0.15 m
goal tolerance. At 0.25 m it passed 0/3.**

The protocol is the [11-22 legged Nav2 mission](../v4-legged-nav-2026-11-22/README.md):
- `nav_obstacle`, goals judged within 0.30 m of truth, heading unchecked;
- seeds 1–3;
- the forward-arc tree that [backs away](../v4-escape-recovery-2026-12-03/README.md).

## The change

`config/robots/unitree_b2.yaml`: `general_goal_checker.xy_goal_tolerance`
goes from 0.25 to 0.15. B2's gait does not walk below a 0.4 m/s command, so
Nav2 stopped it as soon as the estimate entered the 0.25 m circle. With the
estimate 0.08–0.17 m off truth, two of six goals in the
[committed-tree round](../v4-escape-recovery-2026-12-03/README.md) ended
0.32 and 0.42 m off in truth.

## Results

| Seed | Resume A by truth (estimate) | Goal B by truth (estimate) | Result |
|---|---|---|---|
| 1 | 0.139 m (0.194), 47.7 s | 0.065 m (0.052), 15.2 s | pass |
| 2 | 0.112 m (0.086), 14.4 s | 0.193 m (0.168), 23.7 s | pass |
| 3 | 0.261 m (0.019), 14.8 s | 0.085 m (0.080), 20.0 s | pass |

At 0.25 m (12-03 backup-tree round) the same seeds gave 0.323, 0.111 and
an abort for resume A, and 0.128, 0.416 and 0.149 m for goal B.

- No recovery, failed plan or progress abort in any run.
- Seed 1's resume A took 47.7 s against about 14 s for the others.
- Seed 3's resume A passed by 4 cm. Its estimate was 0.24 m off truth there,
  so B2's localization error is now the larger part of its end error.

## Limits

- Three seeds on one backend and one map. B2 is not run on Isaac (it
  drifts) and has no Gazebo profile.
- A tighter circle can make a forward-only robot loop. None did here.

## Reproduce

```bash
docs/status/evidence/v4-b2-goal-tolerance-2026-12-03/run_round.sh
```

Reports are here. Launch logs, TF bags and traces are on SSD under
`robot_lab_runtime/v4-b2-goal-tolerance-20261203`, and their hashes are in
`runtime-sha256.txt`.
