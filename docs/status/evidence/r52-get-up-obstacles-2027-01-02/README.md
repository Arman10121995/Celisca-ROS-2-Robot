# Getting up beside a wall, in a corner, beside a block, on stairs and on a slope

Until now the Go2 and the G1 had only been knocked over on a flat, empty
floor. This folder asks what happens elsewhere, in two steps: many falls with
the real controller in a hand-stepped MuJoCo scene (`probe.py`), then falls on
the running lab (`run_all.sh`).

## Offline

`probe.py` runs `LeggedPolicyController` with the launch's contacts, step and
gains. Each fall starts in a random attitude just clear of the floor and of the
obstacle, and the robot has 40 s. "Up" means that the walking policy has had
the robot back for 4 s, upright and at standing height. Forty falls per place,
seeds 0 to 39, with the controller of commit `0abe713d`:

| Place | Go2 | G1 |
|---|---|---|
| Open floor | 40 | 40 |
| Beside a wall | 40 | 37 |
| In a corner | 40 | 30 |
| Beside a 1 m block | 40 | 32 |
| Stairs, 18 cm steps | 40 | 25 |
| Slope of 10 degrees or more | 40 | 7 |

The Go2 needs nothing. The G1 often repeats the same movement and ends in the
same place again, so several changes to its hand-over were tried in the corner
and beside the block (80 falls, seeds 0 to 39):

| Hand-over | Up, of 80 |
|---|---|
| As it is (5 s attempts, fixed pose between them) | 62 |
| 8 s attempts | 64 |
| Every second pose mirrored | 64 |
| Pose with 0.4 rad of noise | 69 |
| The same and 8 s attempts | 69 |
| **Pose with 0.4 rad of noise, also before the first attempt** | **71** |
| Fixed pose, also before the first attempt | 70 |
| Pose with 0.8 rad of noise | 66 |
| The same, also before the first attempt | 67 |

The best of nine is flattered by being picked, so it was repeated on unseen
falls (seeds 100 to 139) under [rules](RULES.md) written beforehand:

| Place, of 40 | As it is | Candidate |
|---|---|---|
| Open floor | 40 | 40 |
| Wall | 32 | 37 |
| Corner | 29 | 28 |
| Block | 36 | 36 |
| Stairs | 23 | 24 |
| Slope | 14 | 13 |
| **Of 240** | **174** | **178** |

The candidate meets the rules, but the gain is small: four falls of 240 can be
chance. What is clearer is the first attempt, which succeeds more often on flat
ground (54 of 160 falls instead of 31), so the G1 is back on its feet sooner.
On stairs it is the other way round (0 instead of 3 of 40).

The Go2 was not repeated on the unseen falls: neither new setting is in its
get-up policy's `source.json`, so its targets stay the same, which a unit test
in the patch checks.

On slopes the change does not help. The get-up policy was trained on a flat
floor and leaves the trunk 0.1 to 0.2 m above the ground after every attempt.
That needs training on slopes, not another hand-over.

The robot slides or rolls while it tries, so it does not end where it fell. What
decides is the grade where it ends (`grade.py`, all three rows of G1 slope falls
together):

| Grade at the end | G1 up |
|---|---|
| 0 to 4 degrees | 14 of 19 |
| 4 to 7 | 16 of 30 |
| 7 to 9 | 3 of 20 |
| 9 to 11 | 1 of 17 |
| 11 and more | 0 of 34 |

So the G1 can be expected to get up on about 4 degrees, sometimes up to 7, and
not beyond.

`offline/` holds the line of every fall.

## On the running lab

`run_all.sh` pushes the standing G1 over (800 N for 0.2 s) towards a wall, into a
corner, against a block and up the stairs, turned by 0, 90 and 180 degrees, on
MuJoCo and Isaac Sim: 24 falls with the present hand-over, then the same 24 with
`get_up.patch`. After that the Go2 starts on its back in all six places on
MuJoCo, Isaac Sim and Gazebo. PyBullet has no push. `scripts/screen_get_up.py`
judges from simulator truth; on stairs and hills its new `--world` option
measures the height above the ground instead of above zero.

Rules, fixed before the first run:

1. A run passes if the robot fell, got up and stands upright at the end of 60 s.
2. A G1 fall counts if the robot fell with both hand-overs. Every run is listed.
3. The change stays if, over both simulators, the G1 stands up from at least as
   many counted falls as before. Otherwise the patch is taken back. 24 falls
   cannot show a gain of the offline size; they are there to show harm.
4. The Go2 has to stand up from all 18 of its falls; one that fails is traced.
5. The G1 is not tried on slopes. Its limit there is known from above.

`judge.py RUN_FOLDER` prints the result.

**Results:** Pending.
