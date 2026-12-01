# V10: the R7.3 live scan replays repeated (December 1, 2026)

**Status: every accuracy value matches October's exactly.** The October 13
[R7.3 live replays](../r73-localization-benchmark-2026-10-13/live/README.md)
ran again at revision 8db377f5, on the same recorded bags and with
October's commands (`run_round.sh`):
- the plain replay;
- the replay with the biased odometry model;
- the wrong-pose recovery replay.

The bags are Bumperbot on nav_maze, A* with Regulated Pure Pursuit, seeds
23, 37 and 53, three runs each in Gazebo and MuJoCo. They contain the
simulators' own `/scan`, odometry, truth and AMCL.

| Replay | Gazebo | MuJoCo |
|---|---|---|
| plain: ICP point to point/line, NDT, correlative, dead reckoning, AMCL | identical | identical |
| biased odometry | identical | identical |
| wrong-pose recovery (as shipped, and with the gate relaxed) | identical | identical |

"Identical" means every field of `results.json` except revision, host,
label and compute times, compared with no tolerance.

Median per-scan compute (p50), now relative to October:
- Gazebo: 0.90–1.00× (dead reckoning 1.00, ICP point to point 0.98,
  point to line 0.93, NDT 0.94, correlative 0.90);
- MuJoCo: 0.89–0.95×.

These are recorded simulator scans replayed offline, so the matchers saw
the same inputs. Identical results show that the scan-matching and
replay code these runs use did not change their outputs since October.
A new live simulator recording is not part of this round.

## Reproduce

```bash
docs/status/evidence/v10-live-replays-2026-12-01/run_round.sh
```

The bags stay on SSD in `robot_lab_runtime/claude-r73-live-{gazebo,mujoco}/`.
