# Rear-steer car in the warehouse on MuJoCo (December 31, 2026)

**Decision: no setting is adopted and no simulator round is run. The cell stays
failed.** This continues the
[December 7 analysis](../v3-car-seeds-2026-12-07/README.md#the-failed-cell).

The goal (3.875, −1.175) lies behind a pallet. The only way there is a gap of 0.6 to 0.7 m
between the pallet and the wall, and the car is 0.34 m wide. The controller
stops with "collision ahead" while the car swings its rear through the gap.

[offline/loop.py](offline/loop.py) runs the real planner, path follower and map
with a simple car model, without a simulator. Settings were chosen on 16 starts
and then tried on 12 new ones.

One finding on the way: the car's file asks for planner values
(`analytic_expansion_max_length` 1.0, `cost_penalty` 3.0) that never applied.
The launch file sets 3.0 and 2.0 and wins. The other two cars have the same
ignored values. All car results so far were measured with 3.0 and 2.0, so they
stay as they are.

| Planner values | Look-ahead (m) | Collision time (s) | Goals, 16 starts | Goals, 12 new starts |
|---|---:|---:|---:|---:|
| in use | 0.60 | 1.0 | 10 | 3 |
| the car's file | 0.60 | 1.0 | 11 | 2 |
| the car's file | 0.45 | 1.0 | 14 | 6 |
| the car's file | 0.45 | 0.6 | 15 | 5 |
| the car's file | 0.45 | 0.4 | – | 6 |
| the car's file | 0.30 | 0.6 | – | 5 |

A 5 cm wider planner margin was worse (12 to 18 of 28).

The shorter look-ahead looked solved on the starts it was chosen on and reaches
only half of the new ones. A single passing simulator run would have been luck.
[car_lookahead.patch](car_lookahead.patch) keeps that change for reference; it
is not applied. A real solution needs a controller that plans the swing of the
rear, such as a car model in MPPI. In this project MPPI alone still stops 0.07
to 0.19 m short of goals, so that is separate work.
