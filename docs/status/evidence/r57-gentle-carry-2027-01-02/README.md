# Gentle carries for the 2F-140 (R5.7)

On PyBullet the Robotiq 2F-140 on the Franka arm still puts down boxes and arches askew
([earlier rounds](../r57-pybullet-torsion-2026-12-31/README.md)). Its pads lean under load and hold a
wide part along one edge, so the part can turn about the line between the pads. This folder looks at
what makes it turn.

## Two causes

**The hand leans on detours.** When the direct move to the support would hit something, the planner
bends the joints around it, and the hand tips over on the way. In the recorded rounds this happened in
the ninth move of every task, by 21 to 23 degrees. The box, the arch and the off-centre part were then
12 to 14 degrees off level at the end of the carry; the cube was not.
[carry_tilt.py](carry_tilt.py) replans the recorded moves and compares ([output](carry-tilt.txt)).

**The arm starts at full speed.** [start_probe.py](start_probe.py) holds the 100 mm box in the hand alone
and prints how far it turns ([output](start-probe.txt)):

| Speed change | Within 0.03 s | Within 0.3 s |
|---|---|---|
| None | 1.0° | 1.0° |
| 0.3 m/s sideways to the pads | 7.0° | 1.0° |
| 0.3 m/s along the closing direction | 1.0° | 1.0° |
| 0.3 m/s up | 1.0° | 1.0° |

This would explain the box moves 1, 2 and 8, which failed although the hand stayed within 2 degrees of
upright. The probe does not prove that; the round has to show it.

## The change

Two settings in the arm's `pick_place` profile. Without them nothing changes for an arm.

- `carry_max_tilt_deg: 5`: while it holds the object, the hand may lean at most 5 degrees on its way over
  the support. If no joint move does that, the arm raises the hand, moves it over in straight lines and
  lowers it. Only if that is impossible as well may it lean.
- `carry_ramp_s: 0.5`: lifting, carrying and lowering gain and lose speed over half a second.

In the 40 replanned moves the hand stays within 3.5 degrees. Most carries take 0.5 to 1 s longer.
Where the arm has to move in straight lines, and in the move after that, a carry takes up to 21 s.

## Rules, fixed before any result

[run_all.sh](run_all.sh) runs the five tasks on PyBullet with seeds 1 and 2, then the box and the arch on
MuJoCo, Gazebo and Isaac Sim with seed 1. They pass there today.

1. The limits stay: every placement at most 10 mm and 5 degrees off, 10 of 10 moves, and 20 of 20 for the
   camera task.
2. The settings stay if all of this holds:
   - box and arch together place more than 15 of 20 with seed 1 on PyBullet, the number without them;
   - cube and off-centre part pass with both seeds on PyBullet;
   - box and arch pass on the three other simulators.
3. If only another simulator fails, the settings are limited to PyBullet.
4. A PyBullet task counts as solved only if both seeds pass.
5. Every run counts. Only a run that never started is repeated.

## Results

Pending.
