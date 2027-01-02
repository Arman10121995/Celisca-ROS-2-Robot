# R5.3: why the Berkeley Humanoid Lite sometimes falls as it starts to walk (January 2, 2027)

**Status: cause found offline and fixed in the controller; the live round is queued.**

The [December round](../r53-bhl-fork-policy-2026-12-23/README.md) had one fall in 17 walk starts without a known cause.

## Cause

Before the policy drives, the walking controller holds the robot and bends its legs for 2 s. It computes the torques
itself, 250 times a second, from joint states that arrive over ROS. Each measurement is therefore a few milliseconds
old. With the gains it used (120 N·m/rad and 4 N·m·s/rad at the legs), that delay makes the legs sway. The
policy then takes over a swaying robot, and sometimes cannot catch it.

The live records agree. In the second before the walk command, the default policy's 14 recorded starts tilted
0.08-0.27 rad, and four of them more than 0.15. The fall came 0.6 s after the command.

`start_probe.py` repeats the start offline, with the launch's robot, room, policy and controller code. Every control
cycle gets a random delay from the range in the table, and the robot starts with a small random speed. "Sway" is the
largest tilt in the second before the walk command (median of the starts).

| Leg gains | Delay | Fell | Sway |
|---|---|---|---|
| 120 / 4 (before) | 0-3 ms | 0 of 24 | 0.09 rad |
| 120 / 4 | 0-4 ms | 4 of 50 | 0.22 rad |
| 120 / 4 | 0-5 ms | 23 of 50 | 0.26 rad |
| **90 / 2 (now)** | 0-3 ms | 0 of 24 | 0.10 rad |
| **90 / 2** | 0-5 ms | 1 of 50, 0 of 40 | 0.10 rad |
| **90 / 2** | 0-8 ms | 1 of 50 | 0.11 rad |
| 90 / 1.5 | 0-5 ms | 3 of 40 | 0.12 rad |
| 110 / 2 | 0-8 ms | 2 of 50 | 0.11 rad |

The one fall at 0-5 ms came 0.6 s into the ramp, from the random start speed. Without that speed, 40 starts at 0-8 ms
had no fall. Turns of ±0.3 rad/s at 0-5 ms had none in 48 starts. From 2-10 ms, nearly every start falls with any of the
gains tried, so a host that delays the joint states that much cannot run this robot.

## Change

The controller holds and ramps with 90 N·m/rad and 2 N·m·s/rad at the legs and half of that at the arms
(`START_PD_LEGS`, `START_PD_ARMS`). That is still stiff enough to stand: 126 N·m/rad at the ankles against 71 N·m/rad
of toppling moment. It also uses them in the up to 40 ms between the first command and the start of the ramp; until now
the policy's soft gains drove the legs there. The separate standing controller and the policy's own gains are unchanged.

## Live round (`run_all.sh`), rules fixed before it

Twenty 10 s walks at 0.25 m/s with the earlier code and twenty with the new one, in alternating blocks of five, then
three turns each way with the new one. `judge.py` applies the rules. The new gains stay if all four hold:

1. The robot falls in none of the 26 runs with the new gains.
2. Fewer of the new starts sway more than 0.15 rad in the second before the command than of the earlier ones.
3. The median distance is at least 95 % of the earlier one.
4. Every turn ends at 0.25-0.40 rad/s in the commanded direction.

Runs that never start are repeated; every other run counts.

## Results

Pending.
