# Rounded clock stamps on PyBullet, and the walking round again

Status: planned.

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

Pending.
