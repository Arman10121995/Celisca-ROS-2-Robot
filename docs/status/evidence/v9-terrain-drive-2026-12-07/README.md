# V9: driving on generated terrain, four robots on four backends (December 7, 2026)

**Status: implemented, experimental (`scripts/terrain_drive_probe.py`).
The outdoor drive types cross `generated_hills` consistently: the Ackermann car
16/16 on Gazebo, MuJoCo, PyBullet and Isaac, and the tracked robot 11/12 on
the three backends that support it. The two indoor diamond-stance robots
(Bumperbot, Labbot) stall, and where they stall differs widely between
backends.**

Earlier terrain work measured only support height
([R6.7](../../../../ROADMAP.md#r67--terrain-generation-gui-and-four-backend-conversion)).
This round drives on the terrain.

## Protocol

- **World.** `generated_hills`: seed 11, 40 m square, 2 m relief, 129 samples
  (0.31 m cells). There is a flat spawn pad of 1.5 m radius at (0, 0) that
  blends into the hills.
- **Drive.** Each robot spawns on the pad facing a heading and waits until it
  settles (2 mm over 1 s). It then holds 0.3 m/s forward until truth has
  covered 8 m, or for at most 2.5× the nominal time (68 s of simulation).
  - The headings are 0°, 90°, 225° and 315°. Their steepest grades along the
    line are about 21°, 35°, 10° and 13°.
  - These are straight driving lines, not Nav2 missions. A 2D lidar sees
    hillsides as obstacles, so a Nav2 run would test the costmap rather than
    contact.
- **Recorded.** The probe records `/odom/ground_truth` against the generated
  surface:
  - progress (covered, reached means at least 7.6 m) and mean speed;
  - height deviation from the surface;
  - body pitch and roll against the local grade;
  - wheel-joint speed, and the wheel-odometry path over the truth path.
- **Flat baseline.** The same robot drives 5 m on `nav_empty`. Its wall is
  about 6 m from the spawn; the first 8 m flat Gazebo run hit it and is kept
  under `superseded`.
- **Commands.** Gazebo runs in `mode:=slam`, because its controllers start
  only with a navigation stack. The others run in display mode.
  - Bumperbot, Labbot and the Ackermann car take `/cmd_vel`.
  - `lab_tracked` takes `/key_vel`. Its `tracked_control` ignores `/cmd_vel`
    without `navigation:=true`. The first tracked runs used `/cmd_vel`, did
    not move, and are kept under `superseded`.
  - `lab_tracked` had no Isaac model in this round; its launch refused Isaac.
    Later the same day Isaac got the contact-force track plant and the
    vehicle crossed all four lines there (4/4, 0.276–0.288 m/s;
    [R10.7 receipt](../r107-isaac-tracks-2026-12-07/README.md)).
  - Labbot has no Isaac or PyBullet entry in the registry, but its launches
    ran on all four backends.

## Results

Reached means at least 7.6 m covered within 68 s.

| Robot | Gazebo | MuJoCo | PyBullet | Isaac | Flat 5 m |
|---|---|---|---|---|---|
| Ackermann car | 4/4 | 4/4 | 4/4 | 4/4 | 4/4 backends |
| `lab_tracked` | 4/4 | 3/4 | 4/4 | (no model; 4/4 later) | 3/3 |
| Labbot | 1/4 | 1/4 | 4/4 | 0/4 | 4/4 |
| Bumperbot | 0/4 | 1/4 | 3/4 | 0/4 | 4/4 |

### The outdoor robots agree across backends

- **Ackermann car.**
  - Speed: 0.274–0.303 m/s on terrain, against 0.275–0.283 m/s flat.
  - Track: within 0.37 m of the line, with heading changes of at most 3°.
  - Contact: pitch against the local grade 0.9–3.2° RMS, roll 0.2–1.0° RMS,
    and height deviation at most 8 mm RMS (18 mm peak) on every backend.
  - Wheel slip: on Gazebo, wheel odometry over truth was 1.005–1.029.
- **Tracked robot.**
  - Speed: 0.276–0.288 m/s.
  - Contact: pitch against grade 0.3–1.5° RMS.
  - Track odometry over truth: 0.995–1.024.
  - The one miss was MuJoCo on the 35° heading. It covered 5.12 m and slid
    1.5 m sideways off the line, with track odometry 0.85 of truth: the
    robot slid more than its tracks turned.

### The indoor robots stall, and the backends disagree

Both have a diamond stance: drive wheels left and right at the centre, and
passive casters front and back. On every backend they drove 5 m flat at
0.26–0.28 m/s.

- **On terrain**, their wheels kept turning at the commanded rate, but the
  robots slowed or stopped.
  - Bumperbot's wheels turned at 8.7–9.1 rad/s, against 8.3–8.4 rad/s on
    flat.
  - On Gazebo, wheel odometry over truth reached 4.2–4.9 for Bumperbot and
    1.9–8.3 for Labbot, so the wheels were spinning.
  - Body height stayed on the surface (at most 7 mm RMS, except after a
    flip).
- **Where Bumperbot stopped** (m along the line):

  | Heading | Gazebo | MuJoCo | PyBullet | Isaac |
  |---|---|---|---|---|
  | 0° | 4.03 | 7.76 ✓ | 7.88 ✓ | 1.81 |
  | 90° | 3.44 (flipped) | 3.15 (flipped) | 3.67 (rolled 112°) | 1.73 (flipped) |
  | 225° | 4.41 | 5.85 | 6.18 ✓ | 2.14 |
  | 315° | 2.57 | 4.09 | 7.31 ✓ | 1.69 |

  On the 315° line the steepest grade was 4–6° on Gazebo and MuJoCo and
  0.9° on Isaac, so slope does not explain the stalls.
- **Why** (`check_stance.py`, `stance.txt`).
  - A four-point diamond stance is statically indeterminate. The casters sit
    at the wheels' contact plane: 0.5 mm above it on Bumperbot, exactly on it
    on Labbot.
  - Where the terrain puts the casters' midpoint above the drive wheels'
    midpoint, the casters carry the robot and the drive wheels lose their
    load. That happens on a dip along the line, or a crown across it.
  - On `generated_hills` this first happens 1.6–2.7 m from the spawn, where
    the pad blends into the hills. After that it recurs often.
  - Isaac stopped at, or within 0.1 m of, the first such stretch in 5 of 8
    drives. The exceptions:
    - Labbot got further at 0° (4.75 m) and 90° (2.89 m).
    - Bumperbot at 225° stopped at 2.14 m, 0.5 m before the first predicted
      stretch.
  - Gazebo got further, and MuJoCo and PyBullet furthest. That fits softer
    contacts, which let a wheel keep some load through a short stretch, but
    contact forces were not recorded.
  - The Ackermann car and the tracked robot have no casters and did not
    stall.
  - This explanation comes from the geometry and the wheel spin. No variant
    with the casters raised was run, so it is not confirmed by an
    intervention.
- **Flips on the 35° heading.** Bumperbot flipped on Gazebo, MuJoCo and
  Isaac, and rolled 112° on PyBullet. Labbot did not flip; its pitch reached
  35–49°.

## What this means

- **Outdoor robots.** The Ackermann car and the tracked robot are the robots
  to use for terrain missions. Their contact (speed, attitude against grade,
  slip) agrees across backends within the margins above.
- **Indoor robots.** Bumperbot and Labbot are not terrain robots in this
  adapter. Their stall point depends on the backend's contact model, so
  their terrain results are not comparable across backends. The models are
  unchanged, because every flat measurement depends on them.

## Limits

- **One world, one start, four lines, one seed.** The robots drove
  open-loop: no controller corrects heading, so the off-line distance
  includes drift.
- **Time limit.** A drive that "did not reach" may still have been creeping
  when the 68 s limit ended. Mean speeds are in the reports.
- **Mixed modes.** Gazebo runs a navigation stack (`mode:=slam`) and the
  others do not. The command reached the controllers the same way on all
  backends.
- **Not measured.** Walking (A1/Go2) and flight over terrain.

## Reproduce

```bash
docs/status/evidence/v9-terrain-drive-2026-12-07/run_round.sh                     # Bumperbot, Labbot, Ackermann car
ROBOTS=lab_tracked SIMS='gazebo mujoco pybullet' CMD=/key_vel docs/status/evidence/v9-terrain-drive-2026-12-07/run_round.sh
python3 docs/status/evidence/v9-terrain-drive-2026-12-07/check_stance.py
```

Reports: `<robot>.json` (`drives`, with each drive's 0.5 m profile;
`superseded` for the runs described above). Launch logs are on the SSD under
`robot_lab_runtime/v9-terrain-drive-20261207`; their hashes are in
`runtime-sha256.txt`.
