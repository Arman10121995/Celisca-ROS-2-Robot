# Through the doorway with a path-following controller (R5.9)

December 27 baseline in [results](results/) — 15/15 nav_obstacle routes passed and 0/15 mobile_fetch_lab_rooms deliveries passed. See the [later FollowPath trials](../r59-loaded-passage-2026-12-29/README.md) for the revised controller. The conditions below were
written before the round.

In the [first round](../r59-rooms-fetch-2026-12-26/README.md) Stretch 3 stopped
in front of the doorway in 2 of 6 rounds. TIAGo never started the carry, because
the second room was too small for its turn. The room has since been enlarged.

## What changed

Stretch 3 and TIAGo now follow Nav2's path with Regulated Pure Pursuit (RPP)
instead of DWB.

| Setting, both robots | Before | Now |
|---|---:|---:|
| Local controller | DWB | RPP |
| Costmap inflation | 0.55 m | 0.75 m |
| Speed of the turn at the goal | 0.4 rad/s | 0.2 rad/s |

**Why not DWB with other settings.** I rebuilt DWB's scoring rules and ran them
on the enlarged map ([dwbnew.py](dwbnew.py)). Whether a robot arrives depends on
small differences at the start, and no inflation works from every start:

| Start | Inflation 0.55 m | Inflation 0.75 m |
|---|---|---|
| Stretch 3 | stops at (-0.04, 1.47), in front of the door | arrives |
| TIAGo | arrives | stops at the start |
| TIAGo, 0.2 m to the side and turned by 0.3 rad | stops at (-0.12, 1.56), in front of the door | arrives |

**What RPP does on the same paths.** [rppdoor.py](rppdoor.py) follows Nav2's
RPP rules from six pose errors of up to 0.08 m:

| Carry | Inflation | Turn | Arrived | Least room to a wall | Heading error after stopping |
|---|---:|---:|---:|---:|---:|
| Stretch 3 | 0.55 m | 0.4 rad/s | 6 of 6 | 0.05 m | 7.4° |
| Stretch 3 | 0.75 m | 0.4 rad/s | 6 of 6 | 0.10 m | 7.4° |
| Stretch 3 | 0.75 m | 0.2 rad/s | 6 of 6 | 0.10 m | 0.6° |
| TIAGo | 0.55 m | 0.4 rad/s | 6 of 6 | 0.05 m | 9.5° |
| TIAGo | 0.75 m | 0.4 rad/s | 6 of 6 | 0.10 m | 9.5° |
| TIAGo | 0.75 m | 0.2 rad/s | 6 of 6 | 0.10 m | 0.5° |

The turn at the goal is slower because this RPP version does not slow down
before the goal heading. It stops commanding there, and the wheels need time to
ramp down.

These are calculations, not simulator runs. They have perfect wheels and a
constant pose error, and TIAGo's loaded shape is approximated by its base circle
and a block held 0.62 m ahead.

## The round

30 runs. All count, whatever they do.

- **15 missions on `nav_obstacle`**, seeds 1 to 3: Stretch 3 on PyBullet and
  Isaac, TIAGo on MuJoCo, PyBullet and Isaac. A mission passes by the usual
  rules (true position error at most 0.25 m, heading within 15°).
- **15 fetches through the doorway** in `mobile_fetch_lab_rooms`, three for each
  of the same five pairs. A fetch passes by the rules of the first round: block
  placed on the drop table by simulator truth, gripper withdrawn, and arm and
  base never moving together.

What the result decides:

1. RPP stays if no fetch stops in front of the door, and if the four pairs that
   already passed `nav_obstacle` (all but TIAGo on Isaac) pass 3 of 3 again.
2. A fetch pair counts as passed at 3 of 3.
3. TIAGo on Isaac failed `nav_obstacle` before, because its base turns slower
   than commanded. That fault is still open, so failures there do not count
   against RPP.

The earlier missions with DWB, by the same rules: Stretch 3 6 of 6 on PyBullet
and on Isaac; TIAGo 3 of 3 on MuJoCo and on PyBullet, 0 of 3 on Isaac.

`controllers.txt` records which controller each run really loaded.

## Reproduce

`run_all.sh [nav-stretch3-pybullet-1 fetch-tiago-mujoco-2 ...]` runs the cases
under the physics lock and skips finished ones. The fetches use the working
copy of `urdf_pick_place.py`, which has uncommitted changes by another agent;
`revision.txt` records its hash.
