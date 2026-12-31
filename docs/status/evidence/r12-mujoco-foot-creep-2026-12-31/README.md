# Feet of the walking robots creep downhill on MuJoCo (December 31, 2026)

**Status: cause measured, change prepared as a patch, comparison queued.
Nothing is changed in the package yet.**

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

Results: pending.
