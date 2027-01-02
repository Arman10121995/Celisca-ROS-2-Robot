# The motor law of walking robots on PyBullet (January 2, 2027)

**Status: queued, 48 missions.** The rules below were written before the round.

## What goes wrong

A new B2 policy (training run r6, checkpoint 700) climbs a 10° slope on MuJoCo at 0.30 m/s. On PyBullet it leaned back
and fell after 5.8 s, and after 7.0 s with twice the physics rate. With the plain PD law it walks 0.30 m/s on PyBullet
as well, at 500, 1000 and 2000 Hz. So the fault was in our PyBullet motor law and not in the policy.

The law in `joint_pd.py` divided every torque by 1 + x, with x = dt (kd + dt kp) / I. I is the inertia the joint moves
when the leg hangs free. This keeps light legs stable at 200 Hz. But a standing leg carries the whole body, and there
the division only makes the motor weaker than the one the policy was trained with. At 500 Hz the B2's calf motors had
69 % of their trained torque.

## The change

[law.patch](law.patch) divides by max(1, x) instead. Where x is below 1, the joint gets exactly the trained law. That is
the case for all joints but the G1's wrists and ankle rolls (1000 Hz) and the Go2W's wheels (500 Hz). A new test
compares the torque with the trained law; it fails with the old one.

## Offline comparison

Five deployed policies, seven commands each on the flat, 10° and 15° uphill and 10° downhill, 7 s per case. The
reference is the same policy with the same commands on MuJoCo ([mujoco_reference.py](mujoco_reference.py)). Distances
are means over the 28 cases ([law_probe.py](law_probe.py), [compare.py](compare.py), results in [offline](offline)):

| Policy | Rate | Forward, m/s | Sideways, m/s | Turning, rad/s | Lowest body height, m |
|---|---|---|---|---|---|
| Go2 | 500 Hz | 0.025 → **0.006** | 0.007 → **0.004** | 0.010 → **0.005** | 0.292 → 0.312 |
| A1 | 500 Hz | 0.016 → **0.015** | 0.015 → **0.009** | 0.027 → **0.014** | 0.235 → 0.257 |
| B2 | 500 Hz | **0.033** → 0.035 | 0.008 → 0.008 | 0.026 → **0.017** | 0.505 → 0.516 |
| G1 | 1000 Hz | 0.055 → **0.015** | 0.057 → **0.039** | 0.028 → **0.018** | 0.644 → 0.659 |
| Go2W | 500 Hz | **0.024** → 0.026 | **0.016** → 0.020 | 0.016 → **0.015** | 0.346 → 0.348 |

Nobody falls with either law. Every robot stands higher with the new one. The G1 keeps its 1000 Hz: at 500 Hz the new
law is further from MuJoCo in the forward direction (0.094 m/s against 0.078).

## Rules, fixed before the results

1. The 24 goal pairs of the [first PyBullet round](../r12-pybullet-walking-2027-01-01/README.md) run with both laws in
   turn ([cells.txt](cells.txt)): three on the flat `nav_obstacle` and three on `generated_hills_legged` for each of
   Go2, A1, B2 and G1.
2. A mission passes only strictly: the script passes, both goals within 0.25 m of the true pose, standing within 1.0 s of
   Stop. A fall is a trunk tipped past 60°.
3. The new law is adopted if at least as many missions pass in total, no robot passes more than one fewer, and no robot
   falls more often. A tie is enough because the offline comparison already speaks for it.
4. Every run counts; none is repeated for its result. If a report is missing, there is no verdict and the old law stays.

[run_all.sh](run_all.sh) reaches the verdict itself ([judge.py](judge.py)) and keeps the law that won. The rounds queued
behind it contain PyBullet missions too and then run with that law.

## Results

Pending.
