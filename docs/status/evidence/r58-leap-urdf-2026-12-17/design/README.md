# Offline grasp design (PyBullet DIRECT)

`design.py` is the Allegro harness (`../../r58-allegro-urdf-2026-12-10/design/design.py`) made generic for any
`hand_bench` hand. It loads the bench with the lab's `URDFArticulation` contract and the PyBullet spawner's motor rule:
position motors at the declared effort, grip channels capped at kp x error. It then places a post and a block and runs
the cycle: lower, close in stages, lift 5 cm, hold 3 s, lower, open, raise.

- **Block placement.** The block top sits `gap` (2 mm) under the palm link's Bullet AABB at the lowest lift.
- **The AABB margin.** That AABB is 3.2 mm under the palm's boxes: `palm.py` and `palm_fk.py` give 0.28539 m by
  collision corners and by forward kinematics. So the designed gap is 5.2 mm, and `leap_bench.world` uses it.
- **Check against the Allegro.** On the Allegro pose and fixture the harness gives a 47 mm rise and 0.159 rad tilt;
  the lab gave 48 mm and 0.12-0.14 rad.
- **Run.** From this directory, with the workspace sourced.

## Geometry probes

- `probe_pose.py`: link positions at a pose.
- `aabb.py`: link extents. With the fingers and the thumb hanging straight down, about 48 mm separate their inner
  faces, so the block is 40 mm.

## Searches, in order

1. **`search.jsonl` (the first grid, stopped after 107 runs).** It used 5 s and 4 s stages, as the Allegro. No
   candidate held the block. `trace.py` showed why: at 0.35 rad/s the MCP joints reach the block only after about
   5 s, so the hand lifted on about 1 N of contact.
2. **`search2.jsonl` (`search.py`: 7 s and 6 s stages, 324 runs).** 21 candidates lifted the block, none set it
   down. The curled thumb tip (joint 15) sat under the block over the 30 mm post and jammed the descent.
3. **`search3.jsonl` (144 runs).** Thumb first, separate thumb flexions, posts 12-30 mm. Two candidates passed, both
   on the 12 mm post with joint 15 straight.
4. **`robust.jsonl` (162 runs).** Nine candidates around those, each over block placement +-3 mm in x and y and hand
   friction 0.5 and 1.0. MCP 1.85 with joint 14 at 0.25 passed 13 of 18. All five failures were releases with the
   block 3 mm toward the fingers: opening every joint at once knocked it off its post.
5. **`release.jsonl`.** Opening the fingers first passed 18 of 18; opening the thumb first passed 3 of 18.
6. **`release2.jsonl`.** The three-stage release chosen after the first Isaac probe (fingers, thumb flexion, thumb
   swing) also passed 18 of 18.
7. **`post.jsonl` (96 runs).** Posts 12-24 mm, with y offsets down to -6 mm to mimic the Isaac push. The 12 mm post
   passed 23 of 24; wider posts jam the set-down (16 mm: 15/24, 20 mm: 7/24, 24 mm: 1/24).
8. **`release3.jsonl`.** Releasing the thumb flexion together with the fingers passed only 15 of 18 offline.
9. **`release4.jsonl`.** The release now used: fingers open while the thumb flexion is held at its measured angle,
   then the thumb flexion, then its swing. 18 of 18.
10. **Self-contact on Isaac.**
    - **What Isaac shows.** On Isaac the thumb was forced to joint_12 1.90 and joint_13 at its -0.47 limit in
      every run. `../thumb_probe.py` showed it happens in the air too, while the fingers fold.
    - **`selfcol.jsonl`.** The harness gained `self_collision=True`. With it PyBullet does not reproduce the push:
      no thumb self-contact with the block placed nominally or 6 mm in -y.
    - **Lower index targets lose the hold.** MCP 1.6, 1.65 and 1.7 passed 4, 4 and 9 of 24.
    - **`clearance.json`.** Closest distances at the in-air pose: the index fingertip overlaps the thumb tip by
      11.7 mm at MCP 1.85. With the index straight, the middle fingertip is 10.5 mm from it.
11. **`noindex.jsonl`.** The index straight or only partly closed (1.3, 1.5), block y 0.01-0.02. At most 5 of 18:
    the hold needs the index.
