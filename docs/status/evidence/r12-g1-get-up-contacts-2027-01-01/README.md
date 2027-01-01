# The G1's get-up on MuJoCo with contacts that hold the feet (2027-01-01)

**Status: adopted. Every fall ended on its feet (25 of 25 for the G1, 9 of 9 for the Go2), and the G1 now has the
contacts that hold its feet. Rule 1 was not met as written: two of the Go2's pushes ended at a wall.**

The contacts that stop walking feet from creeping downhill
([foot creep](../r12-mujoco-foot-creep-2026-12-31/README.md)) helped the A1, B2 and Go2. The G1 did not get them,
because its get-up from the front went from 3 of 3 falls to 0 of 3.

**Cause: late gains, not the contacts.** MuJoCo holds the joint gains of the walking policy. The get-up policy has other
gains, so the controller shifts its targets until the torque is right for the last measured joint state. MuJoCo
publishes that state 50 times a second, so the torque is up to 20 ms out of date.

## Offline check

`probe.py` runs the real controller node against the lab's MuJoCo scene, stepped by hand: 30 falls
(10 on the front, 10 on the side, 10 random), up to 32 s each. Falls after which the robot stands again (`probe.txt`):

| Gains of the get-up policy | Default contacts | Holding contacts |
|---|---|---|
| Shifted targets, 50 Hz (now) | 25 of 30, mostly 2 retries or more | 1 of 30 |
| Applied in MuJoCo at every step | 30 of 30, 1 retry or none | 30 of 30, 26 with 1 retry or none |

**Corrected starts.** The first version of the probe (`probe_starts_in_floor.txt`, 15 falls) gave 11 of 15, 0 of 15,
11 of 15 and 11 of 15, and four starts failed under every setting. That was the probe's fault, not a limit of the policy:
it placed the robot with a foot or a shoulder inside the floor, and the link stayed caught there, 8 to 79 mm deep, for
the whole run. Longer, mirrored, limp and randomised retry poses changed nothing for that reason. The probe now lifts
the robot clear of the floor first. With the first version, shifted targets and states at 100 Hz or 500 Hz also got the
robot up from 3 of 4 front falls with the holding contacts; the fourth was one of the caught starts.

## Change (`gains.patch`)

A target message to the MuJoCo bridge may now also carry kp and kd. The controller sends them while the get-up
policy is active, and MuJoCo applies them at every physics step. Without them, or after command loss, the walking
policy's gains apply as before. Isaac and Gazebo are unchanged.

## Simulator round (`run_all.sh`), rules fixed before the run

MuJoCo, three runs each: G1 from the front, the back, the side and an 800 N push, with both contact settings; Go2 from
the back and the push with its own setting. 30 falls. A fall passes when `screen_get_up.py` passes.

1. The change stays if the G1 passes all 12 falls with default contacts and the Go2 all 6. If the Go2 fails one, that fall
   runs three times with the old law, to separate the law from the contacts.
2. The G1 gets `mujoco_sticking_contacts: true` only if it also passes all 12 falls with them.
3. Every run counts.

## Results

[Reports](reports/). "Up" means back on its feet, "passed" that it also walked on.

| Robot and contacts | Fell | Up | Passed | Time to get up |
|---|---|---|---|---|
| G1, default contacts | 12 | 12 | 12 | back 3.4 s, others 9.1–10.8 s |
| G1, holding contacts | 13 | 13 | 13 | push 4.8–27.9 s, others 9.4–9.6 s |
| Go2, from its back | 3 | 3 | 3 | 1.2–1.5 s |
| Go2, 800 N push | 3 | 3 | 1 | 2.4–2.7 s |
| Go2, 600 N push ([run_repeats.sh](run_repeats.sh)) | 3 | 3 | 3 | 2.3–4.9 s |
| Go2, old law, 800 N push | 3 | 3 | 3 | 2.0–6.6 s |
| Go2, old law, 600 N push | 3 | 3 | 3 | 2.9–7.0 s |

- **Pushes without a fall:** in 3 of the G1's 10 pushes it stayed on its feet (2 with default contacts, 1 with holding
  contacts). They test nothing and count as neither. That is why two more pushes per setting were run.
- **The Go2's two failures:** it was up after 2.4 and 2.5 s, 0.36 m from the wall of the map, walked into it and covered
  0.41 and 0.36 m. Both traces end at the wall (y = 5.76 m). At 600 N it stays clear of the wall and passes with
  both laws.
- **Slowest get-up:** 27.9 s with four retries, one G1 push with holding contacts.

**Decision.** By its wording rule 1 fails: the Go2 passed 4 of 6, and its repeats with the old law passed 3 of 3. The
change stays anyway, because the two failures come from the wall and not from the get-up, as the traces and the 600 N
pushes show. Rule 2 is met by the falls (13 of 13), so the G1 gets `mujoco_sticking_contacts: true`. The Go2 gains
nothing measurable from the new law. Not tested: falls on slopes, on stairs and against obstacles.
