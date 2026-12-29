# Static world flexes on CELISCA floor 1

On December 26 the [paired comparison](celisca-floor-1.json) on the Jetson
measured a median **2.354 ms** per ordinary physics step and **0.367 ms**
with reuse (6.41×). This comparison used the same private MuJoCo 3.12.0
library in both cases. It times stepping only. It excludes mask updates,
rendering, sensors, ROS and navigation.

The probe was a free 1 kg sphere in the generated `celisca_floor_1.xml`
world with 70,029 collision elements. Each step used identical collision
masks and independent data. The order alternated. Across 400 steps and a
reset halfway through, the probe recorded 400 mesh contacts. The extension
reused the static data 398 times. The initial steps after both resets
recomputed it.

The [comparator](../../../../scripts/compare_static_flex.py) required exact
finite agreement on positions, velocities, accelerations, constraint
forces, contact count, mesh and geometry indices, contact positions,
distances and frames. It also checked vertex positions and element bounds
on three steps. This is one trajectory on one map.

## Reproduce

Follow the [private build and probe instructions](../../../../src/robot_lab_mujoco/vendor/static_flex/README.md)
at `978656544bd6f83095b5c84dc4d8779a782c3396`. The build used the
existing MuJoCo dependency cache and no system library replacement.

- Source `engine_core_smooth.c` SHA-256 `dea0dbe7520a71655623f7da150bce373f861df48539c0303f4989c15c040f0d`
- Local `libmujoco.so.3.12.0` SHA-256 `0b9cd084f189f8ceec5d39a88473eb3d2d15db2cf690b2622dd4418f7ae334ce`
- Build logs and output on the SSD in `$ROBOT_LAB_RUNTIME_ROOT/p4-engine-20261226`

## December 27 ROS clock and Labbot contacts

The [clock samples, physics profiles and paired replays](clock-and-contacts-2026-12-27.json)
are from the Jetson. The timing command launched Navigation headless with
RViz off and normal sensor publication. The navigation lifecycle manager
reported active in each timed run. The clock probe discarded ten wall
seconds after the first clock message and measured the next twenty. Each
number is one run at rest. No navigation goal was sent.

At `b586835a`, Labbot ran first on the normal step path and then with
static reuse in the same private MuJoCo 3.12.0 build. The generated bridge
XML hashes matched within each pair. The two timing windows with reuse
still came in slightly below real time. At `9cf85990`, the opt-in loop
uses an absolute deadline, including the time spent on catch-up ticks.
It retains the existing lag cap and runs full physics on every tick.
The final two columns use the GUI's `static_flex_engine:=true` argument
through ROS launch. In the logs, an increasing `static_flex_reuses_total`
confirms the private step path actually ran.

| Map | Labbot standard | Labbot reuse | Labbot reuse with deadlines | Bumperbot reuse with deadlines |
|---|---:|---:|---:|---:|
| CELISCA floor 1 | 0.610 | 0.983 | 1.000 | 1.000 |
| Dataset hospital | 0.301 | 0.989 | 1.000 | 1.000 |

RTF is rounded to three decimals. The four final windows differ from wall
time by at most 1 ms at the probe's reporting precision. They cannot establish
a strict lower bound of 1. The hospital activation used revision `2b7b26a4`
with the same spawner and stepping code. The original hospital sphere
probe could not load `aws_Carpet_01_collision` directly. After staging
Collada through the spawner's converter, both maps passed the registration
probe with 400 mesh contacts apiece. The launch logs include shutdown
errors from EGL renderer disposal and ROS processes after SIGINT.

The Labbot replays used the complete bridge XML from the reuse run.
Each took 800 steps with equal wheel commands, then reset and took
800 steps with unequal commands, with a 2 ms time step throughout.
Both versions agreed exactly on the same state and contact fields
as the sphere probe. Each recorded 1,598 reuse calls.

| Map | Minimum wheel contact steps per wheel and segment | Travel straight / turning | Mesh contact records | Median step, standard → reuse |
|---|---:|---:|---:|---:|
| CELISCA floor 1 | 321 | 0.276 / 0.211 m | 0 | 2.598 → 0.612 ms |
| Dataset hospital | 320 | 0.263 / 0.204 m | 4,139 | 6.089 → 0.840 ms |

The CELISCA robot remained on the separate floor. Only the sphere
exercised mesh contacts on that map. The replays use scripted wheel
commands and do not test navigation.

## Moving Navigation at 62f45550

[Four seed-1 missions](mission-clocks-2026-12-27.json) used the same
experimental launch option and normal differential-drive profiles.
The [clock tool](../../../../scripts/nav_clock_window.py) read the
bag recorder timestamps from the first to last nonzero command. This
includes the stop, replans and recoveries. Target errors below are
Euclidean ground-truth distances at the end of each attempted goal.
The acceptance test also checks heading, action outcome, settling
and cancel response. All four stopped on cancellation.

| World | Robot | Sim s | Wall s | RTF | Resume A | Near obstacle B | Mission |
|---|---|---:|---:|---:|---:|---:|---|
| CELISCA floor 1 | Labbot | 73.08 | 73.160 | 0.998911 | 0.099 m | 0.086 m | Pass |
| CELISCA floor 1 | Bumperbot | 84.84 | 84.841 | 0.999992 | 0.030 m | 0.085 m | Pass |
| Hospital | Labbot | 208.32 | 208.320 | 1.000001 | 0.192 m | 3.941 m | Both aborted |
| Hospital | Bumperbot | 188.12 | 188.164 | 0.999768 | 0.078 m | 0.189 m | Pass |

Labbot in the hospital finished the first attempt 54.11 degrees off
heading. The progress checker aborted each goal. For ten seconds from
simulation time 44 s, the trace has 200 angular commands at 20 Hz with
an integrated request of approximately 0.88 rad. The measured heading
changed about 0.02 rad. The cause needs a controlled comparison.
All four runs logged increasing reuse counts. None logged the earlier
renderer or GL context destruction errors after the cleanup change.
The separate joy_teleop shutdown warning remains. Three clocks measured
slightly below 1. These runs cannot establish a strict minimum RTF of 1.

## Wheel integration and moving missions at d0f1c8f4

A [fixed-command replay](hospital-turns-2026-12-27.json) isolated the
two wheel servos on Labbot in the hospital. The [replay script](turn.py)
used the same private MuJoCo library, pose, static geometry reuse and
2 ms step for both integrators. It ramped the wheel command to the
equivalent of ±0.15 rad/s yaw and recorded the last 1,000 samples.

| Integrator | Left turn | Right turn | Wheel speed standard deviation | Peak torque |
|---|---:|---:|---:|---:|
| Euler | +0.086 rad | −0.221 rad | 0.74–0.77 rad/s | 5 Nm |
| implicitfast | +0.213 rad | −0.200 rad | 0.003–0.005 rad/s | <0.25 Nm |

The smaller oscillations and reduced drift explain the choice of
implicitfast for a repeat. The integrator changes the entire model's
dynamics. Mesh reuse is a separate option. To reproduce the turn
diagnostic, copy the script beside the original `dataset_hospital-1.xml`
on the SSD, put the repository's `scripts` on PYTHONPATH and select the
private library as in the build instructions.

[Four headless Navigation runs](implicit-mission-clocks-2026-12-27.json)
used seed 1 with `static_flex_engine:=true implicit_wheels:=true`.
Clock windows include all pauses between first and last motion commands.
Distances use the simulator's final base position.

| World | Robot | RTF | Resume A | Near obstacle B | Mission |
|---|---|---:|---:|---:|---|
| CELISCA floor 1 | Labbot | 0.999979 | 0.112 m | 0.057 m | Pass |
| CELISCA floor 1 | Bumperbot | 0.999977 | 0.042 m | 0.102 m | Pass |
| Hospital | Labbot | 0.999832 | 0.105 m | 0.161 m | Pass |
| Hospital | Bumperbot | 0.999999 | 0.062 m | 0.184 m | Pass |

Each clock ratio was slightly below 1.0. These are single-seed navigation
results. Contact comparison with and without mesh reuse at the same
implicit integrator is pending for both robots on both maps.

## December 28 contact comparison with implicitfast

[Four wheel replays](implicit-contacts-2026-12-28.json) at `b6d5c871`
held the integrator and 2 ms timestep fixed. The comparator found no
differences over 1,600 steps per pair with 1,598 reuse calls each.

| Robot | Map | Flex contacts | Normal median ms | Reuse median ms |
|---|---|---:|---:|---:|
| Bumperbot | CELISCA floor 1 | 0 | 2.552 | 0.542 |
| Labbot | CELISCA floor 1 | 0 | 2.596 | 0.609 |
| Bumperbot | dataset_hospital | 7,276 | 6.159 | 0.841 |
| Labbot | dataset_hospital | 4,683 | 6.092 | 0.833 |

Both robots made wheel contact on both maps. The CELISCA drive used
the floor plane and never hit a flex. The hospital runs cover direct
flex contact. Median engine step times exclude ROS, rendering and
navigation. The full mission minimum of 1.0 RTF remains open.

## December 29 moving missions above real time

All four headless seed 1 Navigation runs completed cancel, resume and
the near-obstacle goal. The [clock and mission receipts](mission-clocks-2026-12-29.json)
include the working-tree hashes based on `310fcc02`, launch and bag
digests, reuse counts and goal outcomes. The interval spans the first
and last nonzero velocity commands, including intervening stops.

| Robot | World | Simulated seconds | Elapsed seconds | Real-time factor |
|---|---|---:|---:|---:|
| Labbot | celisca_floor_1 | 61.20 | 58.332 | 1.049159 |
| Bumperbot | celisca_floor_1 | 83.14 | 79.182 | 1.049990 |
| Labbot | dataset_hospital | 61.52 | 58.591 | 1.049997 |
| Bumperbot | dataset_hospital | 189.04 | 180.037 | 1.050006 |

Enable `static_flex_engine:=true implicit_wheels:=true flex_headroom:=true`
after registering the contact comparison for the selected world.
The added option changes only the wall-time pacing cap. The simulator still
executes each integration step and publishes the resulting simulation clock.
All four logs confirm activation, and every run recorded growing reuse
counts. See the [previous same-integrator contact comparisons](#december-28-contact-comparison-with-implicitfast).
Those replays tested identical inputs across engines. They do not prove
identical trajectories across asynchronous ROS runs. Only these two robots,
these two maps and this headless configuration meet the measured target.
