# Rounded clock stamps on PyBullet, and the walking round again

Status: finished. 14 of 24 missions pass and no tick is skipped any more. The G1 passes none.

## The fault

PyBullet, MuJoCo and Isaac build a clock stamp as `int((t - int(t)) * 1e9)`. Cutting instead of rounding leaves
about a third of the stamps 1 ns short (0.02 s · 3 becomes 0.059999999). The walking controller runs its policy on a
20 ms timer that follows this clock. When a stamp on that grid is 1 ns short, the timer does not fire, and at the next
clock message it fires twice.

- `clock_timer.py` plays both kinds of stamps to a 20 ms timer.
- `stamps.py` counts the skipped ticks in the recorded ground-truth stamps of past missions. In the first walking
  missions on PyBullet ([round 1](../r12-pybullet-walking-2027-01-01/README.md)) the policy missed its tick in
  647 of 2681 periods (Go2), 435 of 2059 (A1) and 413 of 1997 (B2).
- MuJoCo publishes 5 ms after the grid and Gazebo sends exact stamps, so neither is affected. Isaac's 5 ms clock delays
  a tick by 5 ms in about a third of the periods, but none is doubled.

`clock.patch` rounds the stamp to whole nanoseconds, on PyBullet only. The other bridges are changed separately, with
their own repeats, because their missions are measured.

## The round

`run_all.sh` repeats round 1 with the same robots, goals, speeds and limits, and adds three walking screens of the Go2W
with its policy named. In round 1 that screen had shown only the robot's display hold.

Rules, fixed before the round:

1. A mission passes if the mission script accepts it, both goals are reached within 0.25 m of the true pose and the
   robot stops in under 1.0 s.
2. The rounding stays whatever the missions show, because it corrects a wrong number. The round replaces round 1 in the
   support matrix, also where it is worse.
3. The launch keeps offering a robot on PyBullet only if it finishes its walking screen without falling and passes at
   least one mission. For the Go2W the screen alone counts, and all three repeats must end without a fall.
4. No setting changes between missions and every run counts.

## The G1's slow walking screen

In round 1's walking screen the G1 covered 9 % of the commanded distance at 0.4 m/s. `launch_gap_probe.py` adds the
launch's differences to the offline run one at a time (0.4 m/s, `launch-gap.json`):

| Difference | Speed in m/s |
|---|---|
| none | 0.40 |
| 30 s standing still first | 0.40 |
| targets 4, 10 or 20 ms late | 0.40, 0.40, 0.42 |
| a second floor at the same height | 0.40 |
| short stamps: 26 % of the ticks missed, then run twice | 0.47, and it leans up to 7.9° instead of 4.4° |
| all together | 0.42 |

None of them explains the slow screen. The short stamps make the walk rougher, not slower. In round 1's missions the G1
also followed its commands: 0.35 to 0.36 m/s at 0.3 m/s on the flat (`command_response.py`). What is left is the way the
screen starts, after the G1 has stepped on the spot for minutes. Round 2 repeats the screen.

## Results

Commit 38999d5a, one run per goal pair. Errors are distances to the true pose ([reports](missions/)).

| Robot | Map | Seed | Goal A (m) | Goal B (m) | Stop (s) | Result |
|---|---|---|---|---|---|---|
| Go2 | nav_obstacle | 1 | 0.14 | 0.17 | 0.12 | pass |
| | | 2 | 0.11 | 0.25 | 0.10 | fail, goal B just outside 0.25 m |
| | | 3 | 0.07 | 0.24 | 0.10 | pass |
| | 15° hills | 1 | 0.11 | 0.14 | 0.12 | pass |
| | | 2 | 0.08 | 0.18 | 0.12 | pass |
| | | 3 | 0.11 | 0.20 | 0.10 | pass |
| A1 | nav_obstacle | 1 | 0.09 | 0.13 | 0.38 | pass |
| | | 2 | 0.09 | 0.08 | 0.34 | pass |
| | | 3 | 0.03 | 0.10 | 0.40 | pass |
| | 15° hills | 1 | 0.05 | 0.05 | 0.44 | pass |
| | | 2 | 0.05 | 0.30 | 0.58 | fail |
| | | 3 | 0.09 | 0.16 | 0.44 | pass |
| B2 | nav_obstacle | 1 | 0.16 | 0.12 | 0.78 | pass |
| | | 2 | 0.23 | 0.11 | 0.18 | pass |
| | | 3 | 0.08 | 0.09 | 0.20 | pass |
| | 15° hills | 1 | 0.09 | 0.15 | 0.34 | pass |
| | | 2 | 0.04 | 0.83 | 0.20 | fail, goal B given up |
| | | 3 | 0.15 | 1.11 | 0.18 | fail, goal B given up |
| G1 | nav_obstacle | 1 | 0.23 | 0.25 | 1.24 | fail |
| | | 2 | 0.13 | 0.14 | 1.04 | fail, stops too late |
| | | 3 | 0.29 | 0.34 | 1.20 | fail, goal B given up |
| | 15° hills | 1 | 0.33 | 2.48 | 1.18 | fail, goal B given up |
| | | 2 | 0.39 | 0.90 | 14.06 | fail, fell after 133 s |
| | | 3 | 0.23 | 0.50 | 1.24 | fail, goal B given up |

| | Go2 | A1 | B2 | G1 | All |
|---|---|---|---|---|---|
| Round 1, cut stamps | 4 of 6 | 5 of 6 | 5 of 6 | 1 of 6 | 15 of 24 |
| Round 2, rounded stamps | 5 of 6 | 5 of 6 | 4 of 6 | 0 of 6 | 14 of 24 |

The totals differ by one mission, so the rounding made no measurable difference to the missions. What it was meant to
correct is corrected: `stamps.py` finds exactly one policy tick in every 20 ms period of all four robots.

Walking screens (share of the commanded distance and turn; the screen asks for 70 %):

| Robot | Command | Forward | Turn | Screen |
|---|---|---|---|---|
| Go2 | 0.4 m/s | 66 % | 94 % | fail, no fall |
| A1 | 0.4 m/s | 74 % | 98 % | pass |
| B2 | 0.6 m/s | 62 % | 95 % | fail, no fall |
| G1 | 0.4 m/s | 1 % | 91 % | fail, no fall |
| Go2W, three runs | 0.4 m/s | 72, 74, 73 % | 86–89 % | pass |

**By rule 3** the Go2, A1, B2 and Go2W stay on offer on PyBullet. The G1 passes no mission, so it may not stay at this
physics rate. [A round at 1000 Hz](../r12-pybullet-g1-rate-2027-01-01/README.md) was already planned for it. It stays
in the launch until that round is judged, because the round starts through the same launch, and it is taken out if the
round does not earn it a place.

### Why missions fail

- **G1:** it creeps forward while it should stand or turn. With correct stamps it still drifts 0.08 to 0.12 m forward
  per radian turned on the spot, in both directions, on flat ground and on hills. The cause is the 500 Hz physics,
  which softens its joints.
- **B2, hills seed 2:** it stood still on a 3–4° slope while navigation asked for 0.40 to 0.43 m/s. The deployed policy
  does not step at slow commands. The [fourth hill policy](../r12-b2-gait-reward-2027-01-01/README.md) does on level
  ground, but [not uphill](../r12-uphill-2027-01-02/README.md).
- **B2, hills seed 3:** the path follower reported a collision ahead near goal B and navigation gave up after
  backing away.
