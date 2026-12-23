# R5.3 / I13: a Berkeley Humanoid Lite policy that holds a turn (December 23, 2026)

**Status: the Berkeley Humanoid Lite now holds a ±0.3 rad/s turn for 60 s and a 0.25 m/s walk for 40 s without a stall. It fell once in 17 walk starts, and it barely walks backwards. MuJoCo only.**

The vendored upstream policy walks, but a held turn on the spot stalls after about two seconds. Rather than train
again, this round screened two published fine-tunes of it from
[promaaa/firefighter-robot](https://github.com/promaaa/firefighter-robot) (MIT, `f6cc0de7`). `f1_v1` and `f3_v1` are the
same leg policy (45 inputs, 12 actions, 25 Hz) trained further with other command mixes.
`scripts/provision_bhl_fork_policy.py` fetches both.

Every row is MuJoCo, `nav_empty`, through the GUI Drive path (`/key_vel`, twist_mux, policy). The command is held for
10 s unless a row says otherwise, and judged by simulator truth. Distances are straight-line, start to end. "Late" is
the yaw rate over the last 5 s. The robot stayed upright in every run except the one fall reported below.

## The three policies as published (`run_screens.sh`, `run_half_rad.sh`, `run_curve.sh`)

One run per cell. Turns show the yaw rate, then the late rate, in rad/s.

| Command | Upstream | f1_v1 | f3_v1 |
|---|---|---|---|
| Walk 0.25 m/s | 2.12 m | 1.59 m | 1.69 m |
| Turn +0.3 | 0.059, late 0.001 | 0.037, late 0.001 | -0.005, late -0.002 |
| Turn -0.3 | -0.027, late -0.001 | -0.030, late 0.002 | -0.032, late -0.008 |
| Turn +0.5 | 0.095, late 0.002 | 0.436, late 0.441 | **0.478, late 0.459** |
| Turn -0.5 | -0.079, late 0 | -0.030, late -0.004 | **-0.502, late -0.519** |
| Arc 0.25 m/s, +0.5 | 0.492 | 0.422 | 0.471 |

`f3_v1` is the only one that turns both ways. Its turn starts between 0.30 and 0.35 rad/s: from 0.35 to 0.45 it held
0.33 to 0.40 to the left and 0.32 to 0.49 to the right. In the -0.35 run it also drifted 1.06 m.

## f3_v1 with the yaw servo (`run_half_rad.sh`, `run_servo.sh`)

The lab's boost-only yaw servo (gain 4) raises the yaw command while the measured rate falls short. That carries
`f3_v1` past its dead zone. The upstream policy also stalls at 0.5 rad/s, so a larger command does not free it.

| Command | Round 1 | Round 2 | Round 3 |
|---|---|---|---|
| Walk 0.25 m/s | 1.76 m | 1.75 m | 1.76 m |
| Turn +0.3, late rate | 0.340 | 0.332 | 0.330 |
| Turn -0.3, late rate | -0.329 | -0.317 | -0.330 |

Arcs at 0.25 m/s and ±0.3 rad/s held 0.35 and -0.34 rad/s late. Turns at ±0.5 held 0.51 and -0.51.

It walks steadily but slowly, at 70 % of a 0.25 m/s command, 68 % of 0.35 and 58 % of 0.5. A -0.25 m/s command moved
it 0.11 m in 10 s.

## The integrated default (`run_default.sh`)

The packaged policy directory carries `lab_adapter.yaml`, which turns the servo on and multiplies forward commands by
1.4. The network itself is unchanged.

| Command (10 s) | Round 1 | Round 2 | Round 3 |
|---|---|---|---|
| Walk 0.25 m/s (2.5 m) | 2.40 m | 2.27 m | 2.41 m |
| Turn +0.3, late rate | 0.333 | 0.328 | 0.332 |
| Turn -0.3, late rate | -0.324 | -0.328 | -0.322 |

One run each: arcs at 0.25 m/s and ±0.3 rad/s held 0.342 and -0.273 rad/s late. 0.15 m/s gave 1.48 m and 0.35 m/s gave
2.91 m. The turns drift 0.19-0.33 m in 10 s. A straight walk curves left by about 0.05 rad/s.

**Longer holds (`run_long.sh`, `run_starts.sh`):**

| Command | Result |
|---|---|
| Turn +0.3 for 60 s | mean 0.352, late 0.337, drift 0.33 m, upright |
| Turn -0.3 for 60 s | mean -0.338, late -0.296, drift 0.40 m, upright |
| Walk 0.25 m/s for 40 s, three runs | 8.35 m each, upright |
| Walk 0.25 m/s for 60 s | **fell about 0.6 s after the command came on** |

The 40 s walks end 8.35 m away and not 10 m because the path curves by about 2 rad. The fall happened at the start, so
the long hold did not cause it. Ten more 10 s starts were run with each policy to see how often this happens:

| Ten walk starts at 0.25 m/s | Fell | Distance |
|---|---|---|
| Default | 0 | 2.39-2.65 m |
| Upstream (`vendor`) | 0 | 1.38-2.22 m in nine; 0.06 m in one, where it stalled |

Over all its straight walks at 0.25 m/s, the default fell once in 17 starts. The cause of that fall was not found.

## Limits

- MuJoCo only: the BHL policy path does not run on the other simulators.
- Backwards it barely moves: 0.09 m in 10 s at -0.25 m/s. The upstream policy walks 2.64 m.
- About one start in 17 ended in a fall. It does not get up again; reset the simulation.
- Flat ground. Terrain and pushes were not run with this policy.
- To use the upstream checkpoint: `bhl_policy_dir:=vendor`.
