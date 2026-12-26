# Could the full NASA Robonaut 2 walk? (December 26, 2026)

The full Robonaut 2 (`asset_r2_description_r2c_sim_full_dynamics` and the related `r2c`/`r2b` entries) is the last
imported legged family without a walking variant or a training in progress. This check asked whether a walking policy is
worth training. No simulator round was run and nothing was trained.

**Decision: no walking policy. The model stays a display and fixed-base entry.**

## What the legs are for

NASA built them for the space station, in weightlessness. Each has seven joints and ends in a gripper that holds
handrails and sockets ([NASA](https://www.nasa.gov/news-release/nasa-developing-legs-for-space-stations-robonaut-2/));
IEEE Spectrum describes them as closer to a second pair of arms than to walking legs
([article](https://spectrum.ieee.org/robonaut-wiggles-its-fancy-new-legs)). A short search found no published walking
configuration.

## What the URDF says

| Quantity | Value |
|---|---|
| Mass | 213 kg |
| Leg joints | 7 per leg, alternating roll and pitch, 330 N·m and 1.0 rad/s each |
| End of the foot | a climbing gripper with a flat patch of about 8 × 13 cm |

[`stance.py`](stance.py) searches for a posture with flat feet, the centre of mass over the support and the joints inside
their limits, and reports the static joint torques ([output](stance.txt)):

| Stance | Found from 12 random starts | Lowest peak torque |
|---|---:|---:|
| Both feet | 11 | 48 N·m |
| One foot | 9 | 261 N·m, 79 % of the limit |

So the model can stand, even on one leg. A slow walk is not ruled out, but a fifth of the torque would be left for
balancing 213 kg on an 8 × 13 cm patch with joints that turn at most 1 rad/s. The result would also describe a use the
robot was not built for. Training time goes to robots that walk.

## Limits

Static only: no dynamics, contacts, joint friction or tipping margin. The search is local, so a posture with a lower
torque may exist.

## If it is taken up later

The motion that fits the robot is climbing: one foot gripper fixed to a rail, the other reaching for the next one, without
gravity. That needs a rail world and a zero-gravity setting in the simulators, not a walking policy.
