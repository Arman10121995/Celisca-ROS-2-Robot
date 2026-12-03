# V9: relocalization starts earlier (December 3, 2026)

**Status: implemented, experimental, opt-in. With the search triggered
below a 0.8 score (was 0.6), the gyro bias passed 11/12 over four backends
(10/12 at 0.6, 3/12 without relocalization). Clean runs passed 12/12 with no
accepted correction. Phantom-near passed 3/6 (2/6 at 0.6, 0/6 without).**

## The change

The relocalization ([first round](../v9-relocalization-2026-12-03/README.md),
[Gazebo/Isaac](../v9-relocalization-gazebo-isaac-2026-12-03/README.md))
searched once the 2 s score had been below the health verdict's 0.6 for
1 s. A 0.1 rad/s gyro bias has turned the estimate 12–15° by then, and
goals landed up to 16° off.

The trigger is now its own parameter, `relocalize_below` (default 0.8).
The health verdict stays at 0.6, and the accept rules are unchanged:
- fit at least 0.8;
- beat the estimate by 0.25;
- shift at most 0.3 m plus 0.3 × the travel since the score was last at or
  above the trigger.

Those rules are what protect a good estimate. Offline, from truth they
accepted nothing in 791 scans, whatever triggered the search.

## Results

The Bumperbot `nav_obstacle` mission is judged by truth (15° heading
limit), goal seeds 1–3. Gyro-bias and clean runs use the EKF on wheel
odometry (Gazebo: its wheel controller). Phantom-near ranges read 0.6 m
short from 20 to 50 s.

| Backend | Gyro-bias | Clean | Phantom-near |
|---|---|---|---|
| PyBullet | **3/3** (worst heading 11.5, 12.4, 9.0°) | 3/3 | **2/3** |
| MuJoCo | **3/3** (6.6, 8.2, 8.1°) | 3/3 | 1/3 |
| Gazebo | 2/3 (13.5, **16.2**, 11.7°) | 3/3 | — |
| Isaac | **3/3** (8.5, 7.2, 12.9°) | 3/3 | — |

Worst heading is the larger truth heading error of the two goals.

At the 0.6 trigger the gyro bias passed PyBullet 3/3, MuJoCo 3/3, Gazebo
2/3 and Isaac 2/3. Gazebo's failure then was a "Failed to make progress"
abort, 31° off. Now it is 16.2° off at a reached goal.

- **Corrections are smaller and more frequent.** Each gyro run accepted
  8–14 corrections (1–7 at 0.6), mostly of 7–10°.
- **Heading at the goals.** The 2 s gap between attempts still lets about
  11° build up, so worst headings are 7–16°. In the 0.6 round they ranged
  0.5–16°, apart from Gazebo's 31° abort. The gain is in the pass counts,
  and within three seeds' noise.
- **Clean.** Three of twelve runs started a search (three attempts in all),
  and none was accepted.
- **Phantom-near.**
  - The gate refused every move during the fault (14–16 attempts per run).
  - Each accepted correction came after the fault ended at 50 s (50.15–51.8
    s, shifts 0.65–0.96 m). It removed the error AMCL had taken from the
    faulted scan.
  - Failures were resume A aborting during the fault, as without
    relocalization.

### Corrections judged by truth

`corrections.json` lists every step in AMCL's map→odom larger than 0.2 m
or 5°, with the estimate's error against truth before and after it.
- **Clean runs:** no step.
- **Gyro runs:** 139 steps.
  - 129 reduced the heading error.
  - Eight moved the position 5–11 cm further off while cutting the heading
    error 4–10°.
  - Two increased the heading error: one by 5° (Gazebo seed 3 at 56.0 s),
    and one where the position improved.
- **Attribution.** AMCL applies an `/initialpose` at its next filter
  update, so steps cannot be split cleanly between the relocalizer and
  AMCL's own corrections. These counts include both.
- **Phantom runs:** every step that made the estimate worse came in the
  fault window. The relocalizer accepted nothing there; those steps were
  AMCL following the faulted scan.

## Limits

- Three seeds per cell, one map. Phantom-near was not run on Gazebo or
  Isaac.
- The 2 s attempt gap bounds how small the heading error at a goal can be
  under a constant gyro bias.
- The default stays off.

## Reproduce

```bash
docs/status/evidence/v9-relocalize-trigger-2026-12-03/run_round.sh
python3 docs/status/evidence/v9-relocalization-2026-12-03/check_corrections.py robot_lab_runtime/v9-relocalize-trigger-20261203
```

Reports are here. Launch logs, TF bags and traces are on SSD under
`robot_lab_runtime/v9-relocalize-trigger-20261203`, and their hashes are in
`runtime-sha256.txt`.
