# Feet sink sideways into MuJoCo's hills (January 1, 2027)

**Status: cause found, corrected in the trainer and in the MuJoCo bridge for walking policies. With the
correction 23 of 26 hill missions pass (24 before it), none with a fall. Policies whose feet press deep into the ground get stuck; the four deployed policies hardly do.**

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
[Go2](shape-go2_moe_cts.json), [G1](shape-g1_robomimic_locomotion.json)):

| Deployed policy | Plane | Heightfield, native | Heightfield, MPR | Sideways contacts, native / MPR |
|---|---|---|---|---|
| B2 | 0.57 / 0.79 / 0.84, 0 falls | 0.49 / 0.77 / 0.85, 0 | 0.57 / 0.79 / 0.81, 0 | 1–5 % / 0–1 % |
| A1 | 0.82 / 0.64 / 0.83, 0 | 0.82 / 0.67 / 0.82, 0 | 0.82 / 0.66 / 0.83, 0 | 0–3 % / 0–1 % |
| Go2 | 0.86 / 1.01 / 0.94, 0 | 0.86 / 1.00 / 0.94, 0 | 0.87 / 1.01 / 0.95, 0 | 0 % / 0 % |
| G1 | 0.94 / 0.94 / 0.91, 0 | 0.97 / 0.94 / 0.89, 3 | 0.96 / 0.94 / 0.91, 1 | 2–5 % / 0–1 % |

The G1's remaining fall is within the rule (one more than on the plane, in one command).

*Correction, same day:* the Go2 was first measured with `go2_himloco`, which the trainer copies but the launch no longer
uses ([that run](shape-go2_himloco.json): 0.96 / 0.29 / 0.84 on the plane, 0.97 / 0.23 / 0.84 with MPR, no falls). The
row above is the default policy, `go2_moe_cts`, with its own joint gains. The verdict is the same.

On corrected ground `go2_moe_cts` holds 80-99 % of every commanded speed at 0, 15 and 25 degrees, sideways at 0.2 m/s
and turning on the spot included, with no fall in 648 runs ([tracking](rejudge/go2_moe_cts-tracking.json)). Its hill missions
are therefore not limited by how the policy follows commands.

### Rule 2: missions

January 1, 2027. All 26 missions ran once ([after/](after/)). Before: the newest runs on the faulty ground, the G1's from the
[foot creep round](../r12-mujoco-foot-creep-2026-12-31/README.md), the others from the [goal arrival
round](../r12-goal-arrival-2027-01-01/README.md).

| Robot | Before, passed | Corrected ground, passed | Error at goal B, median, before / corrected |
|---|---|---|---|
| A1 | 5 of 6 | 4 of 6 | 0.19 / 0.16 m |
| B2 | 3 of 3 | 3 of 3 | 0.08 / 0.06 m |
| G1 | 5 of 6 | 5 of 6 | 0.18 / 0.16 m |
| Go2 | 11 of 11 | 11 of 11 | 0.18 / 0.14 m |
| **All** | **24 of 26** | **23 of 26** | |

- **No robot fell** (`falls.py`; largest tilt 22°, the slope included).
- **The two A1 misses** (15° map pair 3, 25° map pair 2) are route stops, not ground faults. Near goal B Nav2 reports
  "collision ahead" 22 and 29 times and gives the goal up 0.51 and 0.42 m away. No A1 mission before had one such stop. With
  one run per goal pair this does not show whether the correction made the A1 worse.
- **The G1's miss** (25° map pair 1) ends 0.26 m from goal B; the limit is 0.25 m.
- One miss of the A1 and one of the G1 from before pass now.

By the rule the correction stays and these results replace the old ones.

### Rule 3: trained policies on the corrected ground

- **B2 r4** meets all four rules that were fixed [before its training](../r12-b2-gait-reward-2027-01-01/README.md); on
  the faulty ground it had failed three. Its [paired missions](../r12-b2-gait-missions-2027-01-01/README.md) may run.
- **B2 r3** still ignores slow and sideways commands and falls in 3 of 24 starts at 25° with 0.8 rad/s. Not adopted.
- **B2 r2** ignores backward, sideways and 0.2 m/s commands, crouches (0.69–0.77 of its standing height) and falls in 1 of
  24 starts at 25°. Not adopted.
- **A1 r3** follows every command on 15° without a fall, backward and sideways too (0.92 to 1.33 of the commanded speed).
  The deployed policy reaches 0.57 backward, 0.21 sideways and 0.01 and 0.31 in slow turns on the spot. r3 stands at
  0.88–0.92 of its height and falls in 2 of 24 starts when it stands still at 25°. It lost its missions on December 31
  (2 of 11 against 5 of 11), but before the corrections to the ground, the contacts, Isaac's friction and the goal
  checker. It gets a new round of paired missions.
- **A1 r2** follows the commands without a fall up to 25° but crouches at 0.65–0.70 of its height. Not adopted.
- **Go2 r1** follows every command on 15° without a fall (0.83 to 1.20) at 0.87–0.92 of its height. The deployed
  policy does as well in the three commands measured above and turns on the spot, so no missions are planned for r1.
- **B2 r1** was not judged again; r2, r3 and r4 replaced it.
