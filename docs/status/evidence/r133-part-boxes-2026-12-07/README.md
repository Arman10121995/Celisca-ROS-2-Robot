# R13.3 vacuum camera: sock false positives were part boxes (December 7, 2026)

**Status: implemented, experimental.**

- **Finding.** Every sock false positive of the installed detector (retrain 3, score 0.75) on the
  three held-out sets is a localisation error, not a phantom. Each overlaps a
  real sock at IoU 0.1–0.5. 18 of the 24 are a second box on a matched sock, 16 lying
  mostly inside the matched box.
- **Fix.** The loader now drops a sock, shoe or pet-waste box that is at
  least 60 % inside a higher-scored box of its class.
- **Held-out effect.** Sock false positives fall from 6 to 1 and from 17 to
  6, at the cost of one sock (55 → 54/70).
- **Missions.** Three learned-camera missions with the fix and one without
  all pass the cleaning screen.
- **Cables.** Suppression first covered every class, and the robot then
  drove onto a cable. Cables are left out of it.

## Held-out analysis (`heldout/`)

**Dump.** `evaluate_vacuum_detector.py --dump` (new) records every detection
at score 0.5, with the truth boxes, on the three held-out sets used since
November: d1 (32 images), dA (120) and dB (150). It ran on the installed
`auto` checkpoint (sha256 `aa3cc339…`).

**Sweep.** `sweep_vacuum_detector_thresholds.py` (new) recounts each class
at any score with the evaluator's matching. It also classes each false
positive as one of:

- **localisation:** it overlaps its own class's truth at IoU 0.1–0.5;
- **confusion:** it overlaps another class at IoU 0.3 or more;
- **background:** neither.

At 0.75, every false positive of every class was localisation: sock 1/6/17,
cable 0/4/7, pet waste 0/2/3. None was confusion or background.

**Why the sock false positives survive.** Of the 24, 18 duplicate a sock
that is already matched. 16 of those lie at least 60 % inside the matched box,
at IoU 0.17–0.45 with it, so the 0.45 NMS keeps them.

**Score threshold alone (no suppression).**

| Score | dA sock | dB sock |
|---|---|---|
| 0.75 | 28/43, 6 false positives | 55/70, 17 false positives |
| 0.85 | 26/43, 2 false positives | 52/70, 11 false positives |
| 0.90 | 22/43, 0 false positives | 48/70, 6 false positives |

A higher threshold costs recall faster than suppression does.

**Part-box suppression at 0.75**, compact classes, cover 0.6
(`sweep-contained0.6.json`). Each cell is matched / truth (false positives).

| Set | Cable | Pet waste | Shoe | Sock |
|---|---|---|---|---|
| d1 | 8/13 (0) | 4/5 (0) | 12/12 (0) | 4/4 (1) |
| dA | 42/51 (4) | 20/25 (1) | 40/43 (0) | 28/43 (**1**, was 6) |
| dB | 72/86 (7) | 31/52 (**0**, was 3) | 52/58 (0) | 54/70 (**6**, was 17) |

**Cover fraction.** Covers of 0.5 and 0.6 gave identical counts; 0.7 kept
one more sock false positive. All three covers include cables in
`*-allclasses.json`, where cable false positives also fell, 7 → 3 on dB.

## The cable

**All-class version.** The first mission (`missions/all-classes.json`)
also suppressed cable part boxes.

- The cable is 0.8 m long. Its part boxes project to its far end: November's
  run tracked it twice, at x 4.43 and 5.12.
- Without the second track the robot drove onto the cable: its body came
  0.037 m inside the cable's footprint by truth, with no bumper contact.
- Coverage was 83.5 %, so that run failed the 85 % screen.

**Fix.** Suppression is limited to `CONTAINED_CLASSES` (sock, shoe and pet
waste) in `learned_detector.py`. The next runs tracked the cable's second
part again.

## Missions (`missions/`)

**Setup.** The November 17 job: Gazebo, `oomwoo`, the small_house object
world, zone `[4.0, -3.5, 7.5, -0.5]`, `vacuum_detector:=learned`,
`vacuum_detector_model:=auto`, the truth manifest. Clearance is the
smallest distance from the body edge (radius 0.165 m) to each object's
footprint by truth.

| Run | Suppression | Screen | Coverage | Contacts | Stalls | Cable | Sock | Shoe | Pet waste | Extra tracks |
|---|---|---|---|---|---|---|---|---|---|---|
| Nov 17 (retrain 3) | none (before) | pass | 86.9 % | 0 | 0 | 0.691 | 0.326 | 0.286 | 0.482 | 3 |
| all-classes | all classes | **fail** | 83.5 % | 0 | 5 | **−0.037** | 0.332 | 0.222 | 0.458 | 2 |
| compact-1 | compact | pass | 85.7 % | 0 | 6 | 0.223 | 0.182 | 0.246 | 0.274 | 1 |
| compact-2 | compact | pass | 86.1 % | 0 | 3 | 0.362 | 0.261 | 0.153 | 0.449 | 5 |
| off-baseline | none | pass | 87.7 % | 0 | 8 | 0.415 | 0.197 | 0.222 | 0.461 | 2 |

"Extra tracks" are low-count tracks besides the four real objects. Most
were seen once or twice. They include a second cable track at the cable's
far end, which is useful.

**Reading.**

- Stall events and smaller clearances than on November 17 also appear in the
  baseline with suppression off. They come from drift between revisions, not
  from this change. That drift is not investigated here and stays open.
- At mission level, compact suppression is within run-to-run variation. Both
  of its runs pass.
- Single-sighting extra tracks remain with or without it. They come from
  other views, not from part boxes of a seen sock.

## Controls

- `learned_detector.py`:
  - `suppress_contained()`, `CONTAINED_COVER = 0.6`, `CONTAINED_CLASSES`;
  - `LearnedDetector(contained_cover=…)`, where `None` turns suppression off;
  - optional per-class score thresholds, `class_thresh`.
- Node parameters `contained_cover` (negative turns it off) and
  `class_score_thresh` (JSON).
- Launch argument `vacuum_detector_contained_cover`, default 0.6.
- Unit tests cover the per-class thresholds, the part-box rule and the
  exemption for cables.

## Limits

- **Sample.** One map, one checkpoint, three or four runs per condition, and
  Gazebo renders only.
- **Remaining false positives.** Six held-out sock false positives on dB
  remain, all localisation. Pet-waste recall stays the weak class.
- **Still to validate (V1).** Real objects and a held-out room.

## Files

- `heldout/`:
  - `model3-s0.50.json`, the evaluator at score 0.5;
  - `sweep*.json`, the sweeps;
  - `run_dump.sh`.
- `missions/`: the four mission reports and their run scripts.
- `runtime-sha256.txt`: hashes of the dump, sweeps, launch logs and reports
  in `robot_lab_runtime/vacuum-sock-threshold-20261207` and
  `vacuum-learned-mission-20261207{,b,c}`.
