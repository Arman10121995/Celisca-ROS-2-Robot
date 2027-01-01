#!/usr/bin/env python3
"""Measure how high policies carry the body while walking and after stopping.

    body_height.py OUT.json POLICY_DIR... [--slopes 0,15] [--starts 12]

slope_tracking.py reports speed and falls only, so it missed that B2 r2 walks
crouched and squats when it stops. Same starts, plant and deployment code as there.
Each command runs 6 s and is followed by 6 s of zero command. Reported as shares of
the trainer's standing height: the median over the last 4 s of walking, the median
over the last 2 s of standing (10/50/90 % over the starts), and falls.
"""
import argparse, json
from pathlib import Path
import numpy as np
from robot_lab_adapter import legged_training as lt
from robot_lab_adapter.legged_policy import LeggedPolicy, LeggedState, PolicyContract

COMMANDS = [(.4, 0, 0), (0, 0, .5), (.4, 0, .4), (0, 0, 0)]


def measure(directory, slope, starts, sticking=False):
    contract = PolicyContract.load(directory)
    env = lt.LeggedTrainingEnv(contract.source['profile'], 'walk', starts, seed=11, episode_s=1e9,
                               terrain='slopes' if slope else 'flat', slope_deg=slope or 25., sticking_contacts=sticking)
    policies = [LeggedPolicy(contract, model_path=str(Path(directory) / 'policy.onnx')) for _ in range(starts)]
    rows = []
    for command in COMMANDS:
        env.rng = np.random.default_rng(5)
        env.reset_all()
        for policy in policies:
            policy.reset()
        alive, walk, stand = np.ones(starts, bool), [], []
        for step in range(round(12. / env.dt)):
            t = step * env.dt
            asked = command if t < 6. else (0., 0., 0.)
            env.commands[:] = asked
            qpos, qvel = env._split(env.state)
            for i, policy in enumerate(policies):
                policy.step(LeggedState(dict(zip(env.names, qpos[i, env.qpos_index])),
                                        dict(zip(env.names, qvel[i, env.qvel_index])),
                                        qpos[i, 3:7], qvel[i, 3:6]), asked)
            _, _, done, _ = env.step(np.array([p.actions for p in policies]))
            alive &= ~done
            height = env.base_height(env._split(env.state)[0]) / env.stand_height
            if 2. <= t < 6.:
                walk.append(height)
            elif t >= 10.:
                stand.append(height)
        spread = lambda samples: ([round(float(np.percentile(np.median(samples, axis=0)[alive], p)), 3)
                                   for p in (10, 50, 90)] if alive.any() else None)
        rows.append(dict(command=command, falls=int((~alive).sum()), starts=starts,
                         walking=spread(walk), stopped=spread(stand)))
    return env.stand_height, rows


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('out'); parser.add_argument('policies', nargs='+')
    parser.add_argument('--slopes', default='0,15'); parser.add_argument('--starts', type=int, default=12)
    parser.add_argument('--sticking-contacts', action='store_true', help='the contacts the launch uses since 2027-01-01')
    args = parser.parse_args()
    report = []
    for directory in args.policies:
        for slope in map(float, args.slopes.split(',')):
            stand, rows = measure(directory, slope, args.starts, sticking=args.sticking_contacts)
            report.append(dict(policy=directory, slope_deg=slope, stand_height_m=round(stand, 4), rows=rows))
            print('==', directory, slope, 'standing height %.3f m' % stand, flush=True)
            for row in rows:
                print('  ', row['command'], 'falls %d/%d' % (row['falls'], row['starts']),
                      'walking', row['walking'], 'stopped', row['stopped'], flush=True)
            Path(args.out).write_text(json.dumps(report, indent=1) + '\n')
