# V7: fleet reset during a running fleet mission (December 1, 2026)

**Status: every reset that reached a running mission passed by truth, 11 of
11: two members ×3, four ×5, six ×2 and eight ×1. Each result was
invalidated, not scored. A reset requested after a mission had finished
exposed a coordinator race, now fixed. Eight members needed three startup
fixes, and one of their two missions stopped itself under load before its
reset.** The session is `fleet_demo`: alpha is a Bumperbot and beta a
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

## Four Bumperbots (`session-four.yaml`, `fleet4.json`)

Four Bumperbots start at x = −1.0 m, spaced 1 m apart in y. Each has one
goal 2 m ahead, at x = 1.0 m. With four Nav2 stacks, Gazebo ran at about
0.3× real time.

The fleet controller reserves one autonomous route at a time (serial
traffic, its default). The members therefore drive one after another, and
the whole mission takes about 89 s.

| Case | Reset after | Off the reset pose at the request (α / β / γ / δ) | Settled | Reset wall time | Result |
|---|---|---|---|---|---|
| fleet4_1 | 20 s | 0.780 / 0 / 0 / 0 m | 1.10 s sim | 2.78 s | invalidated |
| fleet4_2 | 20 s | 1.360 / 0 / 0 / 0 m | 1.01 s sim | 2.81 s | invalidated |
| fleet4_3 | 20 s | 1.465 / 0 / 0 / 0 m | 1.14 s sim | 2.91 s | invalidated |
| fleet4_mid1 | 50 s | 1.916 / 1.899 / 0 / 0.350 m | 1.07 s sim | 2.85 s | invalidated |
| fleet4_mid2 | 50 s | 1.888 / 1.921 / 0 / 0 m | 1.04 s sim | 2.66 s | invalidated |

- At 20 s, alpha was driving and the other three held queued routes. The
  reset cleared the queues as well.
- At 50 s, alpha and beta had reached their goals, and in mid1 delta was
  under way.
- In all five cases every member ended at its spawn pose, settled, with
  the world clock advancing and no regression.
- The mid-mission cases ran on the coordinator fix below.

### A late reset found a coordinator race (`fleet4_late1`, kept)

A reset requested 90 s in arrived after the mission had **succeeded**:
all four routes reached their measured endpoints in 88.7 s. The job was
already cleaning up.
- The coordinator still accepted the reset.
- `fleet_reset.py` saw no fleet state from the stopping plant and timed out
  after 35 s.
- The result was then marked invalidated, overwriting a measured success.

`ConcurrentRunner.reset` now refuses a run that has finished, or whose
workload has exited: "The run has finished; its result stands". `execute`
marks the job finished before it starts cleanup. Test:
`test_reset_is_refused_once_the_run_has_finished`.

## Six and eight Bumperbots (`session-6.yaml`, `session-8.yaml`)

The layout is the four-member one, with members 1 m apart in y from −2.5
to 2.5 m (six) or −3.5 to 3.5 m (eight). Traffic is serial.

| Case | Reset after | Outcome |
|---|---|---|
| fleet6_mid1 | 50 s | **reset passed**: alpha 1.74 m out, the rest queued; all six back and settled in 1.02 s sim (3.59 s wall) |
| fleet6_mid2 | 50 s | **reset passed**: alpha 1.78 m out; all six settled in 1.01 s sim (3.67 s wall) |
| fleet8_mid1 | 50 s | no session: Gazebo's `/clock` paused while eight members loaded, and the coordinator stopped the job after 10 s without readiness |
| fleet8s_mid1 | 50 s | no session: with a 120 s readiness window, alpha's controller switch timed out (spawner default 5 s wall) and the shared world shut down |
| fleet8s_mid2 | 50 s | session ran; the fleet workload's 45 s startup deadline for the operator lease expired first. The reset was refused, as the run had finished |
| fleet8s_r150_1 | 150 s | **reset passed**: alpha 1.87 m and beta 1.89 m at their goals, delta 0.84 m under way; all eight back and settled in 1.06 s sim (5.92 s wall), clock continuous |
| fleet8s_r150_2 | 150 s | the mission stopped itself at 39 s sim when zeta's feedback went stale ("Physical peer feedback lost"), so the reset was refused |

Peak usage: six members about 5.1 GB and 990 % CPU; eight about 6.9 GB
and 1040 % of the 12-core host.

Three changes made eight members start:
- **Shared-world controller spawners** take `--switch-timeout 60` and
  `--service-call-timeout 60`. These match their existing 60 s
  controller-manager timeout.
- **The coordinator's readiness stall window** is a `RunSpec` field,
  `readiness_stall_s`. The default stays 10 s; `fleet8s.json` uses 120 s.
- **The fleet workload's startup deadline** is a validated field,
  `startup_s`: default 45 s, range 10–600 s. `fleet8s.json` uses 240 s.

At eight members, one of the two runs lost a member's feedback under load,
and the fleet's own safety stop ended it. Eight members on this host are at
its limit.

## Notes

- **The probe's printed `ack` was false for case 1.** It only parsed a
  `/robot_lab/reset` Trigger reply, while the fleet path returns
  `fleet_reset.py`'s JSON. Case 1's `physical_reset.success` is true. The
  probe now accepts either, and the line in `progress.txt` is kept.
- **The single-robot truth listener has nothing to read here.** The fleet
  publishes namespaced truth, so the per-member truth comes from
  `fleet_reset.py`'s trace in each report.
- **Five- and seven-member fleets were not run**, and eight members passed
  one reset in two attempts. R10.1 asks for 3–8 members.

## Reproduce

```bash
docs/status/evidence/v7-fleet-reset-during-mission-2026-12-01/run_round.sh
```

Reports are here; coordinator directories and logs are on SSD under
`robot_lab_runtime/v7-fleet-reset-during-mission-20261201`. Hashes are in
`runtime-sha256.txt`.
