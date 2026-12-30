# R12: ANYmal's walking policy at the model's present mass

Written December 27, before any result. The body-height part was added later that
day, also before the round started.

`anymal_walk_r2` passes the drive check on Isaac in 2 of 3 runs
([reports](../v13-failing-cells-2026-12-26/README.md#four-older-failing-cells)).
In run 2 the robot still moved at 0.064 m/s and turned at 0.13 rad/s after the
stop command. The limits are 0.05 m/s and 0.1 rad/s. An earlier single run on
December 23 missed the first limit as well, at 0.057 m/s.

The policy was trained when the model weighed 53.8 kg. Its mass was
[corrected to 30.4 kg](../p9-mujoco-source-mass-2026-12-23/README.md) afterwards.
Training also used a flat floor without varied friction, sensor noise or delay.
Either could explain the leftover motion; neither is shown to be the cause.

## What the round does

[run_all.sh](run_all.sh) continues from `anymal_walk_r2` for 1,000 iterations
with 2,048 robots on the GPU, at 30.4 kg. It adds a rough floor (3 cm), varied
friction, mass and motors, sensor noise, a 20 ms delay and a tighter tracking
tolerance.

The new run also has a reward for body height, with a weight of -10. The old
policy walks at 0.65 to 0.67 of the standing height of 0.50 m
([measurement](../r12-slope-training-2026-12-26/README.md#other-trained-policies-crouch-too)),
because nothing in its reward opposed that.

The round measures both policies in MuJoCo without noise, then drives the
new one with the same drive check: three runs on Isaac and one on MuJoCo.

## Criteria

All runs count, and the limits of the drive check are unchanged. The new
policy replaces the old one only if:

- all three Isaac runs and the MuJoCo run pass;
- no robot falls in the measurement without noise;
- in that measurement, the median share of the 0.4 m/s forward command it
  reaches is no further from 1 than the old policy's;
- the median body height on level ground, walking and after a stop, is no lower
  than the old policy's (`body_height.py`, run after the round).

## Results

Keep r2. Forward tracking at 0.4 m/s dropped from [87.2%](results/r2.json)
to [64.3%](results/r3.json) of the command. Neither fell in that evaluation.
Both revisions also crouched in the [level height comparison](results/body-height-r2-r3.json).
The three Isaac drive recordings and one MuJoCo recording are in [results](results/).
