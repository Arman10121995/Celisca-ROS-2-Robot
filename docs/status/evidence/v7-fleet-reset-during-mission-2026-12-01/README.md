# V7: fleet reset during a running fleet mission (December 1, 2026)

**Status: 3 of 3 fleet resets passed by truth; each result was invalidated,
not scored.** The session is `fleet_demo`: alpha is a Bumperbot and beta a
labbot, in one Gazebo `nav_empty` world with Nav2 per member. The workload
is the coordinator's fleet Nav2 workload from the October 27 GUI
measurement: alpha to (0.3, −0.5) and beta to (0.3, −1.5). The runs used
revision 1fe9db59.

`reset_probe.py` is the [V11 probe](../v11-reset-during-workload-2026-12-01/README.md),
copied with one fix to its acknowledgement flag (below):
1. The coordinator runs the session and the workload.
2. 20 s after the workload starts, the probe calls
   `ConcurrentRunner.reset(job)`.
3. For a shared-world job, the coordinator stops the workload and runs
   `fleet_reset.py`.
4. `fleet_reset.py` stops every member and waits for Nav2 to be
   cancelled. It then requests scoped entity resets and accepts only
   truth for every member that is:
   - within 3 cm and 0.03 rad of its reset pose;
   - nearly still (≤ 0.02 m/s and ≤ 0.04 rad/s);
   - idle, with Nav2 ready;
   - held that way for 1 s of simulation time with the world clock still
     advancing.

| Case | Off the reset pose at the request (alpha / beta) | Settled | Reset wall time | World clock | Result | Cleanup |
|---|---|---|---|---|---|---|
| 1 | 0.681 / 0.278 m | 1.20 s sim | 2.50 s | 20.90 → 22.87 s, no regression | invalidated | complete |
| 2 | 0.696 / 0.320 m | 1.09 s sim | 2.46 s | 21.35 → 23.21 s, no regression | invalidated | complete |
| 3 | 0.690 / 0.257 m | 1.14 s sim | 2.51 s | 21.37 → 23.25 s, no regression | invalidated | complete |

In every case both members ended at their reset poses, (−0.5, −0.5) and
(−0.5, 0.35), with yaw within 1e-5 rad. The fleet workload's result reads
"A reset was requested during this fleet workload; its result is
invalidated".

## Notes

- **The probe's printed `ack` was false for case 1.** It only parsed a
  `/robot_lab/reset` Trigger reply, while the fleet path returns
  `fleet_reset.py`'s JSON. Case 1's `physical_reset.success` is true. The
  probe now accepts either, and the line in `progress.txt` is kept.
- **The single-robot truth listener has nothing to read here.** The fleet
  publishes namespaced truth, so the per-member truth comes from
  `fleet_reset.py`'s trace in each report.
- **Larger fleets were not run.** R10.1 asks for 3–8 members, and these
  runs had two.

## Reproduce

```bash
docs/status/evidence/v7-fleet-reset-during-mission-2026-12-01/run_round.sh
```

Reports are here; coordinator directories and logs are on SSD under
`robot_lab_runtime/v7-fleet-reset-during-mission-20261201`. Hashes are in
`runtime-sha256.txt`.
