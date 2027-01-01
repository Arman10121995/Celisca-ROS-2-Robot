# Feet sink sideways into MuJoCo's hills (January 1, 2027)

**Status: cause found, corrected in the trainer and in the MuJoCo bridge for walking policies; the missions with the
correction are queued. Policies whose feet press deep into the ground get stuck; the four deployed policies hardly do.**

## What is wrong

On MuJoCo the generated hills are a heightfield. MuJoCo 3.17 builds its contacts from one prism per half cell. Its
native collision routine (the default) looks for the shortest way out of a prism. A loaded foot sits some way into
the ground (the contacts are soft), and from about 2 cm on, the shortest way out is often through the prism's *side*.
The ground then pushes the foot sideways instead of up, so it sinks further in and sticks, as in a bog.

`robot_lab_mujoco/test/test_heightfield_feet.py` shows it for one 32 mm sphere on a 15° slope, as the share of
contacts that push more than 45° off the slope's normal:

| Depth of the foot | 3 mm | 10 mm | 19 mm | 29 mm | 35 mm | 48 mm |
|---|---|---|---|---|---|---|
| Native routine | 0 % | 1 % | 44 % | 68 % | 78 % | 95 % |
| Older routine (MPR) | 0 % | 0 % | 22 % | 29 % | 31 % | 34 % |

With the older routine the sideways contacts that remain come beside upright ones, and the foot does not sink in.

## What it does to a walking robot

[floor_shape.py](floor_shape.py) walks a policy on a uniform slope whose ground is either a true inclined plane, which
has no prisms, or a heightfield of the same surface. First the B2 with its fourth hill policy (12 robots, 15°; share
= median part of the commanded velocity reached; the three commands are 0.4 m/s forward, 0.8 rad/s, and 0.4 m/s with
0.4 rad/s; [all cases](shape-b2_slopes_r4.json), [MPR](shape-b2_slopes_r4-mpr.json)):

| Ground | Physics step | Share of the three commands | Falls of 36 | Sideways contacts |
|---|---|---|---|---|
| Plane | 5 ms | 1.42 / 0.98 / 0.90 | 0 | 0 % |
| Heightfield of the trainer | 5 ms | −0.01 / 0.10 / 0.09 | 2 | 63–69 % |
| The same, MPR | 5 ms | 1.42 / 0.98 / 0.90 | 0 | 10–13 % |
| Plane | 2 ms | 1.08 / 0.97 / 0.76 | 0 | 0 % |
| Heightfield of the missions (0.31 m cells) | 2 ms | 0.09 / 0.94 / 0.32 | 1 | 30–36 % |
| The same, MPR | 2 ms | 1.15 / 0.96 / 0.76 | 0 | 4–6 % |

Stiffer contacts cure it only partly (10–16 % sideways contacts).

## What was affected

How much a policy suffers depends on how deep its feet press. This one's feet sit about 12 mm deep in the middle case
and 27 mm in one of ten; the deployed policies' feet sit 1–3 mm deep, and the fault shows little in them (table under Results).

- **MuJoCo hill missions** of the A1, Go2, B2 and G1 (26 of the recorded ones), probably little. The maps with a
  heightfield are `generated_hills`, `generated_hills_legged`, `generated_ridges`, `generated_flight_ridges`, `rostock_centre` and
  `rostock_traffic`.
- **Training on hills and rough ground with MuJoCo on the processor**: B2 r1–r3, A1 r1–r3, Go2 r1 and the earlier
  rough-ground runs trained on the faulty ground. B2 r4 trained on the graphics card with MuJoCo Warp, which has its
  own collision code without the fault.
- **The offline judge** of those policies on 15° and 25°. Its level-ground results are not affected.

The old results stay as they were recorded.

## Correction

One engine flag, `mjDSBL_NATIVECCD`, selects the older routine. It is set

- in `legged_training.py` for every terrain except `flat`, and
- in the MuJoCo bridge when the scene has a heightfield and the robot walks with a policy that uses the
  [sticking contacts](../r12-mujoco-foot-creep-2026-12-31/README.md) (A1, B2, Go2, G1). Wheeled robots and the gait
  controllers keep the native routine until they are measured themselves.

## Rules, fixed before the results

1. **Uniform slope** ([floor_shape.py](floor_shape.py) `--deployed`, the deployed policy of each of the four robots, 2 ms, the
   heightfield of the missions). A robot gets the correction if, for each of the three commands, its median share with
   MPR is within 0.15 of the plane's and at most one more of 12 robots falls than on the plane.
2. **Missions** ([cells.txt](cells.txt), 26 missions, [run_all.sh](run_all.sh)). A mission passes only strictly: the script passes,
   both goals within 0.25 m of the true pose, standing within 1.0 s of Stop. The correction does not depend on the
   count, because the ground was wrong without it; the new results replace the old ones in the support matrix in both
   directions. Every run counts and none is repeated for its result.
3. **Policies** trained here are judged again on the corrected ground ([rejudge/](rejudge/)). That alone adopts
   nothing: a policy still needs its own round of paired missions.

## Results

### Rule 1: all four robots get the correction

Median share of the three commands and falls of 36, 15°, 2 ms ([B2](shape-b2_robot_lab.json), [A1](shape-a1_legged_gym.json),
[Go2](shape-go2_himloco.json), [G1](shape-g1_robomimic_locomotion.json)):

| Deployed policy | Plane | Heightfield, native | Heightfield, MPR | Sideways contacts, native / MPR |
|---|---|---|---|---|
| B2 | 0.57 / 0.79 / 0.84, 0 falls | 0.49 / 0.77 / 0.85, 0 | 0.57 / 0.79 / 0.81, 0 | 1–5 % / 0–1 % |
| A1 | 0.82 / 0.64 / 0.83, 0 | 0.82 / 0.67 / 0.82, 0 | 0.82 / 0.66 / 0.83, 0 | 0–3 % / 0–1 % |
| Go2 | 0.96 / 0.29 / 0.84, 0 | 0.96 / 0.22 / 0.84, 0 | 0.97 / 0.23 / 0.84, 0 | 0–2 % / 0 % |
| G1 | 0.94 / 0.94 / 0.91, 0 | 0.97 / 0.94 / 0.89, 3 | 0.96 / 0.94 / 0.91, 1 | 2–5 % / 0–1 % |

The G1's remaining fall is within the rule (one more than on the plane, in one command).

### Rule 2: missions

Pending.

### Rule 3: trained policies on the corrected ground

- **B2 r4** meets all four rules that were fixed [before its training](../r12-b2-gait-reward-2027-01-01/README.md); on
  the faulty ground it had failed three. Its [paired missions](../r12-b2-gait-missions-2027-01-01/README.md) may run.
- **B2 r3** still ignores slow and sideways commands and falls in 3 of 24 starts at 25° with 0.8 rad/s. Not adopted.
- The A1, Go2 and B2 r1–r2 runs are still being measured.
