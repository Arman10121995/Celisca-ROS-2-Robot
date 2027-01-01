"""Draw further B2 goal pairs on a map the way sim_nav_mission.py does, before any of them is driven.

usage: new_goals.py MAP.yaml SEED...   prints "seed ax ay bx by"
"""
from pathlib import Path
import sys
from types import SimpleNamespace as NS

import numpy as np
from PIL import Image
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / 'scripts'))
from sim_nav_mission import choose_goals

BODY = (1.10, 0.50)
path = Path(sys.argv[1])
info = yaml.safe_load(path.read_text())
pixels = np.asarray(Image.open(path.parent / info['image']).convert('L'), dtype=float)[::-1]
dark = pixels / 255 if info.get('negate') else 1 - pixels / 255
data = np.full(dark.shape, -1, dtype=np.int16)
data[dark < info['free_thresh']] = 0
data[dark > info['occupied_thresh']] = 100
grid = NS(data=data.ravel(), info=NS(height=data.shape[0], width=data.shape[1], resolution=info['resolution'],
                                     origin=NS(position=NS(x=info['origin'][0], y=info['origin'][1]))))
for seed in map(int, sys.argv[2:]):
    a, b, note = choose_goals(grid, (0.0, 0.0), 0.25, np.random.default_rng(seed), BODY)
    if b is None:
        raise SystemExit(f'seed {seed}: {note}')
    print(seed, *(f'{v:.3f}' for v in (a['x'], a['y'], b['x'], b['y'])))
