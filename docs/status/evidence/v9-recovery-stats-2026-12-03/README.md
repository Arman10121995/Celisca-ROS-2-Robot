# V9: localization recovery times under sensor faults (December 3, 2026)

**Status: measured from recorded runs. Under the 0.1 rad/s gyro bias, AMCL
alone brought the estimate back in 8 of 15 runs, median 31 s after the
fault ended. With relocalization (0.8 trigger) it came back in 12 of 12,
median 0.4 s, worst 7.1 s.** This is the "recovery-time statistics" item of
V9. It needs no new simulation: every V9 fault run since November 22 kept a
TF bag and a truth trace.

## Method

`recovery_stats.py` reads each fault run's TF bag and truth trace (133
runs from twelve rounds). The fault window comes from the condition's
scenario file: the union of its faults' `start_s`–`end_s`.
- **Estimate error:** the map-frame estimate (map→odom composed with
  odom→base) against truth, every 0.1 s.
- **Recovered:** the error stayed within 0.15 m and 5° for 2 s after the
  fault ended. The recovery time is measured from the fault's end.
- **Recording ended:** no recovery, and the recording stopped less than
  10 s after the fault, usually because the mission had finished. These
  are censored, not failures.
- **Not recovered:** still outside the bounds 10 s or more after the fault,
  until the recording ended.

## Results

| Fault | Localization | Backends | Runs | Recovered | Not recovered | Recording ended | Recovery median / max (s) | Median peak error during fault (m / deg) |
|---|---|---|---|---|---|---|---|---|
| noise-dropout | AMCL | 1 backend | 3 | whole mission | — | — | — | 0.12 / 2 |
| occlusion-window | AMCL | 1 backend | 3 | 3 | 0 | 0 | 0.1 / 0.1 | 0.14 / 2 |
| bias-window | AMCL | 1 backend | 3 | 3 | 0 | 0 | 0.1 / 0.2 | 0.13 / 2 |
| blackout-window | AMCL | 1 backend | 3 | 3 | 0 | 0 | 10.7 / 10.8 | 0.29 / 4 |
| scan-delay | AMCL | 4 backends | 12 | 12 | 0 | 0 | 0.0 / 0.1 | 0.12 / 2 |
| near-outliers | AMCL | 4 backends | 12 | 11 | 0 | 1 | 0.1 / 0.1 | 0.13 / 2 |
| phantom-near | AMCL | 4 backends | 15 | 9 | 3 | 3 | 21.3 / 70.7 | 1.01 / 18 |
| phantom-near | relocalization (0.6 trigger) | 2 backends | 6 | 4 | 0 | 2 | 1.7 / 1.7 | 1.02 / 16 |
| phantom-near | relocalization (0.8 trigger) | 2 backends | 6 | 5 | 0 | 1 | 1.7 / 3.2 | 0.97 / 16 |
| wheel-dropout | AMCL | 4 backends | 12 | 12 | 0 | 0 | 0.1 / 0.7 | 0.12 / 2 |
| wheel-bias | AMCL | 4 backends | 12 | 11 | 0 | 1 | 6.0 / 13.9 | 0.92 / 7 |
| gyro-bias | AMCL | 4 backends | 15 | 8 | 5 | 2 | 31.3 / 51.3 | 0.17 / 51 |
| gyro-bias | AMCL random-particle recovery | 1 backend | 3 | 1 | 1 | 1 | 27.8 / 27.8 | 0.17 / 50 |
| gyro-bias | relocalization (0.6 trigger) | 4 backends | 16 | 15 | 1 | 0 | 1.2 / 29.2 | 0.14 / 20 |
| gyro-bias | relocalization (0.8 trigger) | 4 backends | 12 | 12 | 0 | 0 | 0.4 / 7.1 | 0.17 / 14 |

The rounds behind each row are listed per run in `recovery.json`.

- **Scan noise, occlusion, a short range bias, scan delay, outliers and
  wheel dropout** barely moved the estimate (median peak about 0.13 m). It
  was back within 0.7 s of the fault's end.
- **A 15 s scan blackout** took 10.7 s to recover: AMCL waits for motion
  before updating.
- **Phantom-near (ranges 0.6 m short)** pulled the estimate about 1 m off.
  - AMCL alone took a median 21 s to recover, up to 71 s, and three runs
    never did.
  - With relocalization the estimate came back in 1.7–3.2 s. The gate
    refuses moves during the fault; one correction lands once the scan is
    clean.
- **Wheel bias** recovered in a median 6 s (up to 14 s).
- **Gyro bias.** Without relocalization the median peak heading error was
  51°. Five runs never recovered; their largest errors after the fault were
  6.9–10.9 m and 90–173°. AMCL's random-particle recovery did no better. With relocalization
  at the 0.8 trigger the median peak was 14°, and the estimate was back in
  0.4 s (median) after the fault.
- **The one unrecovered 0.6-trigger run** is Isaac seed 2 from before the
  health-node fix, when the node judged no scan.

## Limits

- Recovery is measured against truth bounds that are tighter than the
  mission's goal checks (0.15 m and 5°, held for 2 s).
- Runs end when the mission ends, so slow recoveries can be censored. The
  "Recording ended" column counts them.
- Each row pools seeds and, where listed, backends. Rows have 3–16 runs.

## Reproduce

```bash
python3 docs/status/evidence/v9-recovery-stats-2026-12-03/recovery_stats.py > recovery.json
```

It reads the runtime folders under `robot_lab_runtime/` named in
`ROUNDS`; their hashes are in each round's `runtime-sha256.txt`.
