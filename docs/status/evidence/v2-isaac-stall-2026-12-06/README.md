# V2: a stalled Isaac runtime is reported, not waited on (December 6, 2026)

**Status: implemented, experimental. The cause of the stall itself is open.**

- **The failure.** Twice in 387 recorded Isaac launches (October 19 clean
  host; December 6 `v2-actor-maps-2026-12-06/main/isaac_nav_dynamic_seed3`),
  the Isaac runtime reported ready and then sent nothing more. Its last
  line was "Headless rendering every 12 physics steps". There was no
  odometry, scan or clock, and the mission waited 600 s for a localization
  transform with no error.
- **What changed in the spawner.**
  1. **The stall is reported.** Its health (`/robot_lab/health`) turns ERROR
     ("runtime stalled: no physics state for N s"), and it logs one error
     once the runtime has been ready for 30 s without a physics state. It
     logs "stepping again" if states resume. A ready runtime sends a state
     every physics step, even at 0.05× real time.
  2. **The executor never blocks on the runtime.** Commands to the runtime
     (drive and policy targets, reset) now go through a bounded outbox and
     a writer thread. Before, they were written to its stdin on the
     executor, so a runtime that stopped reading filled the pipe and froze
     every timer, the health check included. Drive targets are resent every
     cycle, so a full outbox drops them; the count is reported as
     `dropped_writes` in the health status.

## Live check (`run_check.sh`)

Isaac display (Bumperbot, `nav_obstacle`). After readiness and 20 s of
stepping, the Kit runtime processes are frozen with SIGSTOP for 40 s, then
resumed with SIGCONT.

| Build | When the stall was reported | Health during the freeze |
|---|---|---|
| Health check only (`events-blocking.txt`) | **at SIGCONT**, 40 s after the stop | (not recorded) |
| With the writer thread (`events.txt`) | **31 s after the stop**, during the freeze | ERROR "no physics state for 31 s … 40 s", then `running` |

- **First build.** The error appeared only after the runtime resumed. The
  executor had been blocked writing drive targets into the full pipe, so in
  a genuine hang it would never have reported.
- **Second build.** The error came on time (`health-summary.txt`), and
  `dropped_writes` reached 969 during the freeze.

## Regression

The Bumperbot `nav_obstacle` mission on Isaac (seed 1) with the writer
thread **passed**: resume A 0.071 m and 1.1°, goal B 0.102 m and 0.5° by
truth. There were no stall reports. The Isaac launch and spawner tests also
passed: 95 tests, plus `test_isaac_runtime_stall.py`.

## Limits

- **Detection only.** The session still has to be restarted; the runtime
  is not respawned. Respawning Kit mid-session would lose the scene, the
  robot state and the sensor streams.
- **Cause unknown.** The runtime hangs between its last setup step
  (headless camera rendering) and its first physics step, about once in
  200 launches. Neither recorded hang left more than that last line.
- **Frozen, not hung.** The freeze was simulated with SIGSTOP; a real hang
  has not been seen since the change.

## Reproduce

```bash
flock /workspace/molar/robot_lab_runtime/physics-qualification.lock docs/status/evidence/v2-isaac-stall-2026-12-06/run_check.sh
docs/status/evidence/v2-isaac-stall-2026-12-06/run_mission.sh
```

Logs are on the SSD under `robot_lab_runtime/v2-isaac-stall-20261206`, with
the first build's in `…-blocking`. Their hashes are in
`runtime-sha256.txt`.
