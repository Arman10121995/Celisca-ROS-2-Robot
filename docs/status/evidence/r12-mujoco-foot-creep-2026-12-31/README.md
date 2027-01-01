# Feet of the walking robots creep downhill on MuJoCo (December 31, 2026)

**Status: the A1, B2 and Go2 get the change, the G1 does not. With that choice 20
of 26 hill missions pass instead of 15. The setting is switched on by
[per_robot.patch](per_robot.patch), whose installation is queued.**

## What was seen

Most hill missions that do not pass are on MuJoCo. In their recordings the
robots move downhill while odometry says that they stand still or walk another
way. Median downhill creep in mm/s, true motion against leg odometry over one
second ([creep.py](creep.py)):

| Robot | Simulator | 0–5° | 5–10° | 10–15° | 15–20° | 20–25° |
|---|---|---:|---:|---:|---:|---:|
| Go2 | MuJoCo | 6 | 12.5 | 23.5 | 42 | 58 |
| Go2 | Gazebo | 0 | 0.8 | 1.4 | 7.9 | 5.1 |
| A1 | MuJoCo | 8.6 | 18 | 27 | 46 | 89 |
| A1 | Isaac | 0.4 | −1.3 | −0.3 | 9.6 | 32 |
| B2 | MuJoCo | 12 | 24 | 43 | 61 | – |
| B2 | Isaac | 0.3 | 0.6 | 0.7 | 3.6 | – |
| G1 | MuJoCo | 0.2 | 7 | 10 | 11.5 | – |

The missions are a biased sample (three seeds, different goals), so this table
only shows where to look.

## Cause

MuJoCo's friction is soft: a contact that carries a sideways load moves slowly.
The speed depends on the contact settings and on the weight of the link that
touches the ground. A foot is light and carries a quarter of the robot, so it
creeps quickly. A heavy box on the same slope hardly moves.

The walking robots ran with MuJoCo's default contacts (pyramidal friction cone,
`impratio` 1). Robots with grippers already use the elliptic cone and `impratio`
10. MuJoCo Menagerie's own A1, Go1 and Spot models use the elliptic cone and
`impratio` 100.

[creep_probe.py](creep_probe.py) runs the deployed policies without ROS on a
tilted plane: 5 ms steps, 0.4 m/s for four seconds,
then zero. At 20°, walking uphill, downhill and across
([all values](creep_probe.json)):

| Robot | Contacts | Creep while standing (mm/s) | Slip while walking (mm/s) | Speed / command |
|---|---|---|---|---|
| Go2 | default | 78, −6, 47 | 294, 119, 196 | 0.68, 1.00, 0.59 |
| Go2 | elliptic, 10 | 1.7, −60, 1.7 | 115, 31, 61 | 1.10, 0.76, 0.75 |
| A1 | default | 32, 30, 42 | 117, 102, 203 | 0.49, 1.09, 0.66 |
| A1 | elliptic, 10 | 1.2, 1.1, 3.1 | 61, 33, 60 | 0.76, 0.90, 0.91 |
| B2 | default | 48, 46, 39 | 333, 98, 197 | −0.32, 0.39, 0.61 |
| B2 | elliptic, 10 | 1.8, 1.8, 1.8 | 73, 2, 60 | 0.50, 0.01, 0.73 |
| G1 | default | fell, 17, 13 | fell, 42, 82 | fell, 1.40, 0.83 |
| G1 | elliptic, 10 | fell, 3.7, 1.1 | fell, 7, 25 | fell, 1.32, 0.80 |

- `impratio` 100 is little better than 10, and the G1 stumbles with it.
- Five extra no-slip iterations with the default cone do not help at 20°.
- The Go2's −60 is not sliding: it steps uphill by itself when it stops.
- **B2:** its policy responds weakly to slow commands. At 0.4 m/s down a 20°
  slope it "walked" at 0.39 of the command only because it slid. Without the
  sliding it stands ([creep_b2.py](creep_b2.py)). It may therefore do worse with
  the change.
  In the recorded missions Nav2 mostly commands 0.5 m/s. There it walks 0.39 to
  0.42 m/s on Isaac, where it does not slide, on slopes from 18° down to 12° up,
  without standing still ([b2_response.py](b2_response.py)). Its speed setting
  therefore stays as it is.

Earlier versions of the probe tilted the floor after the model was compiled.
MuJoCo then keeps using contact boxes of the level floor. Those tables were
wrong and are not kept.

## Change

[sticking_contacts.patch](sticking_contacts.patch): on MuJoCo every robot that
walks with a policy gets the elliptic cone and `impratio` 10, as the grippers
have. Its test loads a 0.2 kg foot with 40 N on a 20° slope: 18.6 mm/s before,
0.93 mm/s after.

## Comparison, fixed before any result

[run_all.sh](run_all.sh) runs the same set twice under one lock, with the
current build and then with the patch:

- 26 hill missions at the goals in [cells.txt](cells.txt), taken from the
  earlier rounds;
- for the A1, Go2, B2 and G1 one flat mission and the Stop test on the hills;
- the walking screen for these four and the Go2W;
- the Go2 on the 18 cm stairs at three speeds, and get-up of the Go2 and G1.

Rules:

1. The change is kept only if more hill missions pass after it than before, in
   total. The usual limits apply: 0.25 m from the goal in truth, stopped within
   1.0 s.
2. If one robot passes fewer hill missions than before, each goal it lost is
   repeated twice. If either repeat fails, that robot keeps the old contacts.
3. Every other check that passed before must pass after. A lost one is repeated
   three times with both settings; the change is dropped for that robot if it
   passes less often.
4. All runs count, also those that fail for another reason.

## Results of the round

Hill missions that pass:

| Robot | Missions | Before | After | Still failing after (error at the missed goal) |
|---|---:|---:|---:|---|
| Go2 | 11 | 8 | 10 | `hills_legged` seed 2 (0.274 m) |
| A1 | 6 | 2 | 4 | `hills_legged` seed 2 (0.267 m), seed 3 (fell) |
| B2 | 3 | 1 | 2 | `hills_legged` seed 2 (0.270 m) |
| G1 | 6 | 4 | 5 | `hills` seed 2 (0.253 m) |
| **Total** | **26** | **15** | **21** | |

Rules 1 and 2 are met: the total rises and no robot passes fewer.

The A1's seed 3 was a fall, not a navigation error. Just after the first goal it
turned at 0.8–0.9 rad/s while walking at 0.3–0.4 m/s across a slope of about 20°,
tipped over and rolled 1.8 m downhill onto its back. The walking controller
stopped the legs, as it should, but Navigation kept commanding the fallen robot
for about 100 s before it gave up. [falls.py](falls.py) finds the moment a robot
tips past 60° in a mission recording. This is the only fall in the 60 missions of
the two halves. What tipped it is not known.

*January 1, 2027:* the fall has not come back. The A1 drove the same goals three more times in the
[goal-arrival rounds](../r12-goal-arrival-2027-01-01/README.md) and stayed within 18° of upright, and all 123 missions
of those rounds ended upright. Its cause is still unknown.

Other checks:

- **Gained:** the A1's walking screen and the Stop tests of the Go2 and the B2
  failed before and pass after.
- **Unchanged:** the 18 cm stairs at all three speeds, the Go2's get-up, and the
  G1's walking screen and Stop test pass in both halves.
- **Lost: B2, flat mission.** It stopped 0.296 m from its second goal; before it
  was 0.157 m. The two halves had chosen different goals, so this pair does not
  compare the contacts alone.
- **Lost: G1, getting up from its front.** Before it stood after 15.2 s and two
  retries. After it was still down after eight.
- **Not run: the Go2W's walking screen.** The screen starts robots in mode
  `slam`, which the Go2W does not have. It failed to launch in both halves.

## Repeats

Rule 3 asks for three repeats of each lost check with both settings.
[run_repeat.sh](run_repeat.sh) ran them, and the Go2W's screen in mode `loc`.
The B2 drives to the goals of its lost run every time: (−3.325, −3.925) and
(−7.175, −4.775). A robot that passes less often with the change keeps the old
contacts.

January 1, 2027, three runs each ([reports](repeat/)):

| Check | Before | After | Decision |
|---|---|---|---|
| B2, flat mission: error at the second goal | 0.268, 0.320, 0.260 m | 0.292, 0.294, 0.321 m | equal, keeps the change |
| G1, getting up from its front | 3 of 3, after 15–22 s | 0 of 3 | keeps the old contacts |

- **B2:** the mission script (limit 0.30 m) passes two of three runs with either
  setting. None meets the 0.25 m of rule 1. So this mission misses its goal with and
  without the change; its one pass before the round was at other goals.
- **G1:** with the change it was still down after 50 s in every run. Why its get-up
  needs the softer contacts was not examined.
- **Go2W: still not measured.** In mode `loc` on MuJoCo a walking policy starts only
  if it is named, which the script did not do. The robot stood still in both halves.
  It keeps the default contacts.

## Per-robot setting

The patch of the round changed every robot with joint PD control on MuJoCo. That
includes ANYmal, Valkyrie and the multi-legged gait robots, which nobody had
measured. The contacts are therefore off by default now and switched on per robot
with `mujoco_sticking_contacts: true` in `robots.yaml` (A1, B2 and Go2), or for one launch
with `mujoco_sticking_contacts:=true`.

The G1 loses the one hill mission it had gained, so the total is Go2 10, A1 4,
B2 2 and G1 4: 20 of 26.

[run_per_robot.sh](run_per_robot.sh) installs the setting, runs its tests and
repeats the G1's get-up three times. January 1, 2027: 57 tests pass and the G1 got up
in all three runs, after 15, 15 and 10 s ([reports](per_robot/)). The setting is installed.
