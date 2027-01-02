# B2: walk without stamping (January 1, 2027)

**Status: cancelled before it started (January 2).** The rules below were written for the run and now apply to the
[next one](../r12-b2-balanced-gait-2027-01-02/README.md).

## The fault

The fourth B2 hill policy, r4, [walks at every speed](../r12-b2-gait-reward-2027-01-01/README.md) but stamps: its
fastest landings reach 4.2 m/s, the deployed policy's 0.9 m/s. The rewards that taught it to step say nothing
about how a foot comes down.

## The change

`--soft-landing` in the trainer adds one penalty, `feet_impact`: the squared downward speed a foot had one policy
step (20 ms) before it touches the ground. It is the `feet_impact_vel` term of
[Walk These Ways](https://github.com/Improbable-AI/walk-these-ways) (MIT).

The weight comes from what finished policies would pay per second on a 15° slope with weight 1, next to the gait
rewards they earn with r4's weights ([landing_cost.py](../r12-b2-gait-reward-2027-01-01/landing_cost.py), 16 robots):

| Command | Deployed policy pays / earns | r4 pays / earns |
|---|---|---|
| 0.4 m/s forward | 0.19 / 1.5 | 1.33 / 5.0 |
| 0.2 m/s forward | 0.00 / 0.2 (stands still) | 1.19 / 5.0 |
| 0.5 rad/s turn | 0.04 / 1.1 | 1.06 / 5.1 |

> Correction, January 2: the "pays" figures were measured along the shin, not downwards
> ([why](../r12-b2-balanced-gait-2027-01-02/README.md#results)). In the world frame the deployed policy pays 0.14 at 0.4 m/s and
> r4 7.8. Setting the feet down gently is therefore worth more than the next sentence says.

With weight 1 r4 can gain about one point per second by setting its feet down gently, and walking still pays far more
than standing still.

The run continues r4 from its last checkpoint for 1,500 iterations with all its other settings
([run_training.sh](run_training.sh)). The critic learns alone for the first 50 iterations, because the reward changed.

## Rules

r5 may drive paired missions only if all of these hold. The first four are r4's, unchanged.

1. Median body height is at least 0.85 of the standing height, walking and after a stop.
2. No falls in the 216 starts on level ground, and at most 2 of 216 on each of 15° and 25° hills.
3. At 0.2 m/s forward it reaches at least half the speed (median), on level ground and on 15° hills.
4. At 0.4 m/s forward, 0.8 rad/s, and 0.4 m/s with 0.4 rad/s on level ground it is closer to the command than the
   deployed policy in at least two of the three, and at most 0.1 further off in the third.
5. The fastest 1 % of landings are at most 1.5 m/s in the
   [probe that found the stamping](../r12-b2-gait-reward-2027-01-01/landing_speed.py) (r3, without gait rewards: 1.48).

Its missions are then the same 16 as in [r4's round](../r12-b2-gait-missions-2027-01-01/README.md). It is compared with
the policy that drives the B2 after that round, and replaces it only if it passes more in total and no simulator
passes fewer.

It is one run with one seed. A failed rule is reported as it is, and the limits stay.

## Results

None. The run was to continue r4, and r4 turned out [not to walk uphill](../r12-uphill-2027-01-02/README.md): its gait
reward had outweighed the speed it was asked for. This run would have kept that weight. The next run starts from the
deployed policy again, with a smaller gait reward and this landing penalty.
