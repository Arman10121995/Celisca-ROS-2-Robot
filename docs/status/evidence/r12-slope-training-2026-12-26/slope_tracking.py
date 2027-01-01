#!/usr/bin/env python3
"""Measure how policies follow velocity commands on the trainer's hills.

    slope_tracking.py OUT.json POLICY_DIR... [--slopes 0,15,25] [--starts 24]

Every policy runs through the deployment code (legged_policy.LeggedPolicy) from the
same starting places, headings and hills, on the nominal plant without noise. Reported
per command and slope: mean velocity over the last 4 of 6 s in the body frame, the
share of the command achieved, and falls.
"""
import argparse, json, math
from pathlib import Path
import numpy as np
from robot_lab_adapter import legged_training as lt
from robot_lab_adapter.legged_policy import LeggedPolicy, LeggedState, PolicyContract

COMMANDS = [(.4, 0, 0), (-.3, 0, 0), (0, .2, 0), (0, 0, .5), (0, 0, -.5), (0, 0, .8), (.4, 0, .4), (.2, 0, 0), (0, 0, 0)]


def measure(directory, slope, starts, seconds=6., settle=2., sticking=False):
    contract = PolicyContract.load(directory)
    env = lt.LeggedTrainingEnv(contract.source['profile'], 'walk', starts, seed=11, episode_s=1e9,
                               terrain='slopes' if slope else 'flat', slope_deg=slope or 25., sticking_contacts=sticking)
    policies = [LeggedPolicy(contract, model_path=str(Path(directory) / 'policy.onnx')) for _ in range(starts)]
    rows = []
    for command in COMMANDS:
        env.rng = np.random.default_rng(5)          # the same starts for every command and policy
        env.reset_all()
        for policy in policies:
            policy.reset()
        alive, sums, count = np.ones(starts, bool), np.zeros((starts, 3)), 0
        for step in range(round(seconds / env.dt)):
            env.commands[:] = command
            qpos, qvel = env._split(env.state)
            for i, policy in enumerate(policies):
                policy.step(LeggedState(dict(zip(env.names, qpos[i, env.qpos_index])),
                                        dict(zip(env.names, qvel[i, env.qvel_index])),
                                        qpos[i, 3:7], qvel[i, 3:6]), command)
            _, _, done, _ = env.step(np.array([p.actions for p in policies]))
            alive &= ~done
            if step * env.dt >= settle:
                qpos, qvel = env._split(env.state)
                sums += np.column_stack([lt._quat_rotate_inverse(qpos[:, 3:7], qvel[:, :3])[:, :2], qvel[:, 5]])
                count += 1
        each = sums[alive] / count
        asked = np.array(command, float)
        size = float(asked @ asked)
        share = each @ asked / size if size else np.linalg.norm(each[:, :2], axis=1)
        rows.append(dict(command=command, falls=int((~alive).sum()), starts=starts,
                         mean=np.round(each.mean(0), 3).tolist() if len(each) else None,
                         **{'share' if size else 'drift_m_s': [round(float(np.percentile(share, p)), 3)
                                                               for p in (10, 50, 90)] if len(each) else None}))
    return rows


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('out'); parser.add_argument('policies', nargs='+')
    parser.add_argument('--slopes', default='0,15,25'); parser.add_argument('--starts', type=int, default=24)
    parser.add_argument('--sticking-contacts', action='store_true', help='the contacts the launch uses since 2027-01-01')
    parser.add_argument('--own-gains', action='store_true', help="the policy's own gains, where they are not the trainer's "
                        '(go2_moe_cts)')
    args = parser.parse_args()
    report = []
    for directory in args.policies:
        if args.own_gains:
            lt.template_directory = lambda robot, directory=directory: directory
        for slope in map(float, args.slopes.split(',')):
            rows = measure(directory, slope, args.starts, sticking=args.sticking_contacts)
            report.append(dict(policy=directory, slope_deg=slope, rows=rows))
            print('==', directory, slope, flush=True)
            for row in rows:
                print('  ', row['command'], 'falls %d/%d' % (row['falls'], row['starts']), row['mean'],
                      '10/50/90 %', row.get('share', row.get('drift_m_s')), flush=True)
            Path(args.out).write_text(json.dumps(report, indent=1) + '\n')
