#!/usr/bin/env python3
"""How well the trunk's speed can be read from the observations a walking policy gets.

    speed_from_observations.py OUT.json RUN_DIR [--checkpoint latest.pt] [--envs 32] [--steps 1500]

Rolls the policy out in its training environment (its noise, delay and randomised physics, no
action noise) and fits the forward and sideways trunk speed from the last 1, 5 and 15 observations,
once with a linear fit and once with a small network. A quarter of the robots is kept for
the error. An error near "command" means the observations say no more about the speed than the
command does. "slow" is the error averaged over 1 s, the part that becomes drift.
"""
import argparse, json
from pathlib import Path
import numpy as np
import torch
from robot_lab_adapter.legged_templates import TEMPLATES
from robot_lab_adapter.legged_training import LeggedTrainingEnv, Randomization, _quat_rotate_inverse
from robot_lab_adapter.ppo import ActorCritic

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
parser.add_argument('out'); parser.add_argument('run'); parser.add_argument('--checkpoint', default='latest.pt')
parser.add_argument('--envs', type=int, default=32); parser.add_argument('--steps', type=int, default=1500)
args = parser.parse_args()
torch.set_num_threads(1); torch.manual_seed(1)
saved = torch.load(Path(args.run) / 'checkpoints' / args.checkpoint, map_location='cpu', weights_only=True)
run = saved['run']
model = ActorCritic(run['obs_dim'], run['act_dim'], tuple(run['hidden']))
model.load_state_dict(saved['model'])
env = LeggedTrainingEnv(run['robot'], run['task'], args.envs, seed=7, threads=1, episode_s=run['episode_s'],
                        randomization=Randomization(**TEMPLATES.get(run['robot'], {}).get('randomization', {})),
                        obs_noise=run['obs_noise'], latency_s=run['latency_ms'] / 1000,
                        sticking_contacts=run.get('sticking_contacts', False))
obs, falls = env.reset_all(), 0
frames, speeds, commands, age, ages = [], [], [], np.zeros(args.envs, int), []
for _ in range(args.steps):
    qpos, qvel = env._split(env.state)
    speeds.append(_quat_rotate_inverse(qpos[:, 3:7], qvel[:, 0:3])[:, :2].copy())
    frames.append(np.array(obs)); commands.append(env.commands[:, :2].copy()); ages.append(age.copy())
    with torch.no_grad():
        action = model.distribution(torch.as_tensor(obs, dtype=torch.float32)).mean.numpy()
    obs, _, done, info = env.step(action)
    falls += int(info['fallen'].sum())
    age = np.where(done, 0, age + 1)
frames, speeds, commands, ages = map(np.array, (frames, speeds, commands, ages))
second = int(round(1 / env.dt))
held = np.arange(args.envs) >= args.envs * 3 // 4


def summary(error, valid, standing):
    """RMS of the error (m/s, forward and sideways), of its 1 s mean, and of both while standing."""
    def rms(e, use):
        return np.sqrt((e[use] ** 2).mean(0)).round(3).tolist() if use.any() else None
    total = np.cumsum(np.concatenate([np.zeros((1, *error.shape[1:])), error]), 0)
    slow = (total[second:] - total[:-second]) / second
    # A 1 s window counts when one episode covers it whole.
    whole = (ages[second - 1:] >= second + 14) & valid[second - 1:]
    return dict(all=rms(error, valid), slow=rms(slow, whole), standing=rms(error, valid & standing),
                standing_slow=rms(slow, whole & standing[second - 1:]))


standing = np.linalg.norm(commands, axis=-1) < .05
use = ages >= 15          # every length is judged on the same samples
report = dict(run=args.run, checkpoint=args.checkpoint, falls=falls, samples=int(use.sum()),
              seconds_per_robot=args.steps * env.dt, unit='m/s, [forward, sideways]')
test = use & held[None]
report['speed'] = summary(speeds, test, standing)
report['command'] = summary(speeds - commands, test, standing)
print('falls', falls, 'samples', report['samples'], '\nspeed  ', report['speed'], '\ncommand', report['command'], flush=True)
for length in (1, 5, 15):
    stack = np.concatenate([np.roll(frames, back, 0) for back in range(length)], -1).astype(np.float32)
    train = use & ~held[None]
    mean, std = stack[train].mean(0), stack[train].std(0) + 1e-6
    x, y = (stack[train] - mean) / std, speeds[train]
    a = np.concatenate([x, np.ones((len(x), 1), np.float32)], 1)
    weight = np.linalg.solve(a.T @ a + 1e-2 * len(a) * np.eye(a.shape[1]), a.T @ y)
    everything = ((stack - mean) / std).clip(-10, 10)
    linear = np.concatenate([everything, np.ones((*everything.shape[:2], 1), np.float32)], -1) @ weight
    net = torch.nn.Sequential(torch.nn.Linear(x.shape[1], 128), torch.nn.ELU(), torch.nn.Linear(128, 64), torch.nn.ELU(),
                              torch.nn.Linear(64, 2))
    optimizer = torch.optim.AdamW(net.parameters(), 1e-3, weight_decay=1e-2)
    tx, ty = torch.as_tensor(x), torch.as_tensor(y, dtype=torch.float32)
    for _ in range(15):
        for index in torch.randperm(len(tx)).split(512):
            optimizer.zero_grad(); ((net(tx[index]) - ty[index]) ** 2).mean().backward(); optimizer.step()
    with torch.no_grad():
        network = net(torch.as_tensor(everything)).numpy()
    for name, estimate in (('linear', linear), ('network', network)):
        report['%s_%d' % (name, length)] = summary(speeds - estimate, test, standing)
        print('%-8s %2d frames' % (name, length), report['%s_%d' % (name, length)], flush=True)
Path(args.out).write_text(json.dumps(report, indent=1) + '\n')
