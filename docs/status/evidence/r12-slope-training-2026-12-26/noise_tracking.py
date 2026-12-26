#!/usr/bin/env python3
"""slope_tracking.py for one policy with and without its training noise.

    noise_tracking.py OUT.json RUN_DIR [CHECKPOINT] [--slopes 0,25] [--starts 24]

The noise is the checkpoint's own action noise, drawn anew at every step as in training.
If a command is followed with noise and ignored without, the noise is what moves the robot.
"""
import argparse, json
from pathlib import Path
import numpy as np
import torch
import slope_tracking

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
parser.add_argument('out'); parser.add_argument('run'); parser.add_argument('checkpoint', nargs='?', default='latest.pt')
parser.add_argument('--slopes', default='0,25'); parser.add_argument('--starts', type=int, default=24)
args = parser.parse_args()
saved = torch.load(Path(args.run) / 'checkpoints' / args.checkpoint, map_location='cpu', weights_only=True)
std = saved['model']['log_std'].exp().numpy()
rng = np.random.default_rng(1)


class Shaken(slope_tracking.LeggedPolicy):
    scale = 0.

    def step(self, *a, **k):
        result = super().step(*a, **k)
        self.actions = self.actions + self.scale * std * rng.normal(size=std.shape)
        return result


slope_tracking.LeggedPolicy = Shaken
report = []
for scale in (0., .4, 1.):
    Shaken.scale = scale
    for slope in map(float, args.slopes.split(',')):
        rows = slope_tracking.measure(str(Path(args.run) / 'policy'), slope, args.starts)
        report.append(dict(run=args.run, checkpoint=args.checkpoint, noise_scale=scale, action_std=std.round(4).tolist(),
                           slope_deg=slope, rows=rows))
        print('== noise', scale, 'slope', slope, flush=True)
        for row in rows:
            print('  ', row['command'], 'falls %d/%d' % (row['falls'], row['starts']), row['mean'],
                  '10/50/90 %', row.get('share', row.get('drift_m_s')), flush=True)
        Path(args.out).write_text(json.dumps(report, indent=1) + '\n')
