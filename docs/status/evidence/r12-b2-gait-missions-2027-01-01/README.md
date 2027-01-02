# B2 missions: the deployed policy against r4 (January 1, 2027)

**Status: stopped after 3 of 16 pairs. r4 is not adopted.** The round ran only because r4 met the four rules of
[the training](../r12-b2-gait-reward-2027-01-01/README.md); `judge.py` checked
them. It read the measurements on the
[corrected hills](../r12-heightfield-feet-2027-01-01/README.md), where all four
held. The first ones were made on hills that pushed feet sideways, and three
rules failed there.

## Setup

Both policies drive the same 16 missions, in turn, on the same code:
MuJoCo and Isaac, six goal pairs on `generated_hills_legged` and two on
`nav_obstacle` (`cells.txt`), 32 missions in all.

Hill pairs 1 to 3 and both flat pairs are the ones earlier rounds used. The
deployed policy passes nearly all of them, so they alone could hardly show an
improvement. Hill pairs 4 to 6 are new: `new_goals.py` draws them with the
mission's own rules and the next three seeds, before either policy drove them.

## Rules

A mission passes if the script reports `passed`, both goals are at most 0.25 m
off by the simulator's pose and the robot stops within 1.0 s of a cancel.

r4 replaces the deployed policy only if it passes more missions in total and no
simulator passes fewer. Every run counts.

## Results

MuJoCo, `generated_hills_legged`, errors by the simulator's pose:

| Goal pair | Deployed policy | r4 |
|---|---|---|
| 1 | passes: 0.11 m, 0.10 m, stop 0.28 s | fails: 0.15 m, 0.92 m (given up), stop 1.88 s |
| 2 | passes: 0.08 m, 0.17 m, stop 0.30 s | fails: 2.00 m (timeout), 0.91 m (given up), stop 1.30 s |
| 3 | passes: 0.05 m, 0.08 m, stop 0.24 s | fails: 2.58 m (timeout), 1.76 m (timeout), stop 1.80 s |

Neither policy fell. r4 stood in front of hills it was asked to climb. The
[cause](../r12-uphill-2027-01-02/README.md) was found offline while the third
pair ran: at 0.4 m/s, the speed navigation sends, r4 does not walk uphill at
all. The average over random headings that the training's rules use had hidden
that.

I therefore stopped the round after the third pair, before any result of the
other 13 was known. This is less than the rules asked for, so it is no full
comparison: Isaac and the flat map were not driven. It is enough to keep the
deployed policy. The next policy has to
[climb offline first](../r12-b2-balanced-gait-2027-01-02/README.md).

Reports: [reports/](reports/), order and times: [progress.txt](progress.txt).
