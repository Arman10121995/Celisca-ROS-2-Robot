# V2: the two failing Gazebo cells again, with the localization health monitor (December 1, 2026)

**Status: small_house passed 3/3; simple_office failed 0/3 from AMCL drift.
The monitor flagged three of the four reported successes that were wrong in
truth, and gave one false alarm in the sparse room.** On November 28,
Gazebo small_house passed 1 of 3, and simple_office failed with Nav2
reporting resume A reached 4.9 m off in truth
([round](../v2-more-maps-2026-11-28/README.md)).

The setup:
- the same Bumperbot mission (`scripts/sim_nav_mission.sh`) on goal seeds
  1–3, judged by truth at 0.30 m and 15°;
- `localization_health:=true`, recording the scan-to-map score with each
  goal result ([monitor](../v9-localization-health-2026-12-01/README.md));
- revision fc680b4e, one lock hold per run.

| Run | Resume A: truth, estimate vs truth, health | Goal B: truth, estimate vs truth, health | Mission |
|---|---|---|---|
| small_house 1 | 0.053 m, 0.05 m, 0.957 | 0.070 m, 0.03 m, 0.975 | **pass** |
| small_house 2 | 0.092 m, 0.06 m, 0.903 | 0.084 m, 0.03 m, 0.925 | **pass** |
| small_house 3 | 0.040 m, 0.02 m, 0.904 | 0.084 m, 0.04 m, 0.874 | **pass** |
| simple_office 1 | reported reached, **3.71 m**, 3.73 m, **0.044** | aborted 1.03 m off | fail |
| simple_office 2 | reported reached, **0.334 m**, 0.31 m, 0.714 | reported reached, **0.452 m, 20°**, 0.49 m, **0.300** | fail |
| simple_office 3 | reported reached, **0.633 m**, 0.63 m, **0.075** | reported reached, 0.040 m, 0.08 m, **0.444** | fail |

Bold marks truth failures and flags below 0.6.

- **Gazebo small_house: 3/3 here.** Seed 1 logged one "Failed to make
  progress" and recovered. The cell now stands at 4 of 6 runs, across two
  failure modes (heading not settling, RPP collision stops) and four
  passes. It is not stable yet.
- **Gazebo simple_office: 0/3, the same AMCL drift.** In each run the
  estimate differed from truth by about the truth error, so localization,
  not control, failed. The room has no walls, only four pieces of furniture
  and a floor board.
- **The monitor on simple_office:**
  - It flagged three of the four reported successes that failed in truth:
    3.71 m, 0.63 m, and 0.45 m with 20°.
  - It missed seed 2's resume A, 0.334 m off, which scored 0.714 (healthy).
  - It flagged seed 3's goal B at 0.444 although the robot was 0.04 m from
    the goal and its estimate 0.08 m from truth. In this sparse room the
    scan agrees poorly with the map even near the right pose.
  - Its calibration (nav_maze, walls everywhere) does not carry over to an
    open room unchanged.
- **The monitor on small_house** scored every goal healthy (0.87–0.98).

## Reproduce

```bash
docs/status/evidence/v2-gazebo-health-2026-12-01/run_round.sh
```

Reports are here. Launch logs and TF bags are on SSD under
`robot_lab_runtime/v2-gazebo-health-20261201`, with hashes in
`runtime-sha256.txt`.
