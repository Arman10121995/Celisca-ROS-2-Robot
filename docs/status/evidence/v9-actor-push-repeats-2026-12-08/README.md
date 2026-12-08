# V9: the walker shove, repeated (December 8, 2026)

**Status: measured. The push differs by backend, and every backend repeats
itself exactly.** The December 6 walker-shove case
([V2 actor maps](../v2-actor-maps-2026-12-06/README.md#contact-contact-run_contactsh))
was run twice more on each backend, with no change. Every repeat gave the
same push, to the millimetre, as on December 6. The spread between backends
is therefore a property of how each one models the person. It is not run
noise.

## Protocol

`run_repeats.sh`, the December 6 `run_contact.sh` with `actor_collisions:=true`:

- **Setup.** Bumperbot parked at (6.5, −2) on `walker_east`'s path in
  `nav_dynamic`, with no goal.
- **Measured.** `scripts/check_actor_contact.py` records truth for 70 s of
  simulation time.

## Results

| Backend | Dec 6 push | Repeat 2 | Repeat 3 | Heading change (all three) |
|---|---|---|---|---|
| Gazebo | 0.461 m | 0.461 m | 0.461 m | 20.1° |
| MuJoCo | 1.231 m | 1.231 m | 1.231 m | 137.6° |
| PyBullet | 1.532 m | 1.532 m | 1.532 m | 1.4° |
| Isaac | 1.300 m | 1.300 m | 1.300 m | 27.2° |

## Why they differ

The person is modelled differently on each backend:

- **MuJoCo:** a mocap body.
- **PyBullet and Isaac:** kinematic bodies.
- **Gazebo:** an 80 kg body without gravity, commanded to the scripted pose
  every step (`robot_lab::ActorColliders`).

The friction between person and robot also follows each engine's defaults
and combine rule. The robot is carried on until it slides off the person's
side, so where it slides off depends on the contact model and the friction
pair.

## Decision

The magnitudes were not tuned to match. There is no physical reference for
how far a walking person pushes a parked robot, so matching any one backend
would be arbitrary. The result stands as measured:

- the shove is deterministic on every backend;
- it is consistent within each backend;
- it differs up to 3.3× between backends.

A physical push measurement would be needed to choose a target.

## Files

- **Script.** `run_repeats.sh`, with `progress.txt`.
- **Results.** `<backend>_rep-<n>.json`.
- **Runtime.** Logs are in `robot_lab_runtime/v9-actor-push-repeats-20261208`;
  hashes are in `runtime-sha256.txt`.
