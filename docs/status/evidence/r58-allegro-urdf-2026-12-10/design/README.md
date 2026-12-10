# Offline grasp design (PyBullet DIRECT)

`design.py` loads the bench with the lab's `URDFArticulation` contract and the PyBullet spawner's motor rule (position
motor at the declared effort; grip channels capped at kp x error), a 30 mm post and the 50 mm, 100 g block, then runs
the cycle (lower, close, lift 5 cm, hold 3 s, lower, open, raise). Run from this directory with the workspace sourced.

- `search.py`, `local.py`, `fine.py`: the first (two-point pinch) design and its placement window (`fine.jsonl`).
- `cage.py`, `cage2.py`: the fold-over grasp, each candidate scored over the block +-3 mm and hand friction 0.5/1.0.
- `verify.py`, `staged.py`, `staged2.py`: wider checks and the staged close (fingers, then thumb).

The searches ran before the link/joint renaming (dots to underscores); `staged*.py` use the renamed bench.
