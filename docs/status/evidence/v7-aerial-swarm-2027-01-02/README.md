# Flights of three and four drones in one session (V7/R10.3, January 2, 2027)

Until now only two PX4 X500s have flown together
([October 29](../aerial-r103-2026-10-29/README.md)). Dispersion, rendezvous,
flocking and the loss of a member during a formation have never been measured.
This round flies all of them with three and with four drones.

## Flight

[aerial_swarm_probe.py](../../../../scripts/aerial_swarm_probe.py) starts the
normal session launch on Gazebo in `nav_empty`, a 12 x 12 m room, and sends the
commands that the GUI would send:

1. Takeoff check, then takeoff to 1.5 m.
2. Formation at (0, 0, 3.5), drones 3 m apart.
3. A planned formation route: 2 m sideways, then 1 m up.
4. Dispersion for 30 s, rendezvous for 30 s, flocking for 20 s.
5. Formation at (0, 0, 3.5) again, with `loss_policy: replan`.
6. One drone in the line lands through its own landing service. The others have
   to form up again beside its landing column.
7. The operator's heartbeat stops. Every drone has to land by itself.

Before the round, the probe was tried with three and with four drones
against the real group controller, with simple moving points in place of PX4 and
Gazebo. Both sizes passed in the end; the nearest two drones were 2.32 and 2.47 m apart.

## Rules, fixed before the round

Positions, speeds and times come from the simulator's body poses and their
stamps, never from the drones' own estimates. A flight passes if all of these hold:

| Step | Rule |
|---|---|
| Takeoff | The check is accepted for every drone within three attempts. It is never bypassed. All fly within 60 s |
| Each formation | Within 90 s every drone is at most 0.35 m from its slot and slower than 0.15 m/s, for 2 s |
| Route | It completes, and every drone comes within 0.35 m of its slot at both anchors |
| Dispersion | The nearest pair ends at least 1 m further apart than it began, and at least 4 m apart |
| Rendezvous | The widest pair ends closer than it began, and at most 3.5 m apart |
| Flocking | The centre moves at least 2 m, and no drone's path differs by more than 20 degrees from it |
| Member loss | The lost drone lands and disarms. The others settle in their new slots, at least 2.15 m from its column |
| Operator loss | Every drone lands and disarms within 60 s |
| Whole flight | Two airborne drones are never closer than 1.8 m |

The commanded minimum is 2 m, or 2.5 m from a lost drone's column; the limits
above allow for the error of the drones' position estimates. Times are simulated.

Each group size flies three times. Every flight counts, also one that stops early.
A group size is qualified on this map if all three pass.

Run with [run_all.sh](run_all.sh).

## Results

**Neither group size is qualified.** One of three flights passed. I stopped the
round after the third, because the cause of the failures was found and the
remaining flights would only have shown it again.

| Flight | Result | Inertial gaps over 20 ms, per minute and drone | `Accel #0 fail: TIMEOUT!`, per minute and drone |
|---|---|---|---|
| [3 drones, run 1](drones3_run1.json) | Failed. All nine steps done, but two drones came within 1.72 m (limit 1.8 m) | 38.6 | 1.60 |
| [4 drones, run 1](drones4_run1.json) | Failed. The drones were never all ready for takeoff within 150 s | 111.2 | 3.98 |
| [3 drones, run 2](drones3_run2.json) | Passed. Nearest pair 1.98 m | 31.5 | 1.59 |

In run 1 a drone suddenly dropped by about 1 m: late accelerometer data had
given PX4 a wrong vertical speed. With four drones the same late data kept PX4's checks before
takeoff from passing. Even the passed flight came close to the limit for two
drones and had as many timeouts as the failed one.

The data came late because one PX4 plugin floods Gazebo's discovery with
about 18,000 packets per second. The
[repeat round](../v7-aerial-swarm-repaired-2027-01-02/README.md) explains it and
flies with the repair.

Two single-core calculations of mine ran beside the first two flights and the
start of the third, on a host that the flights already loaded to about 70 %. They were
paused for the rest. They may have made the first two flights worse.
