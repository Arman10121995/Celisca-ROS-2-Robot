#!/usr/bin/env python3
"""Speed of one walking policy straight up, across and down a uniform slope.

    uphill.py OUT.json ROBOT POLICY_DIR [--slopes 0,7,15] [--speeds 0.4,0.6] [--cases "field 2 ms mpr,field mpr"] [--stand 2] [--delays 4]

slope_tracking.py starts with random headings and reports the average, which hides a
policy that cannot climb. Here four robots each start facing up, across and down the
slope, stand for two seconds and then get a forward command. Reported is the speed
along the trunk over the last 5 of 10 s. The policy runs through the deployed code
with its own gains; "field 2 ms mpr" is the launch's physics step, "field mpr" the
trainer's 5 ms. The targets reach the joints --delays ms late (whole physics steps);
launch_delay.py measured 1 to 8 ms, median 4, in a MuJoCo launch. One thread.
"""
import argparse, itertools, json, math, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'r12-heightfield-feet-2027-01-01'))
import floor_shape
from robot_lab_adapter import legged_training as lt
from robot_lab_adapter.legged_policy import LeggedPolicy, LeggedState, PolicyContract

DIRECTIONS = {'up': 0.0, 'across': math.pi / 2, 'down': math.pi}    # the surface rises along +x
ROBOTS = 4                                                          # per direction


def walk(env, policies, headings, speed, stand, delay):
    """Mean forward speed of every robot over the last 5 of 10 s, nan after a fall."""
    env.rng = np.random.default_rng(5)
    env.reset_all()
    qpos, _ = env._split(env.state)
    qpos[:, 3:7] = np.stack([np.cos(headings / 2), 0 * headings, 0 * headings, np.sin(headings / 2)], axis=1)
    env.max_latency_substeps = round(delay / 1000 / env.contract.dt)
    env.latency[:] = env.max_latency_substeps
    env.last_targets = env._targets()
    for policy in policies:
        policy.reset()
    alive, speeds = np.ones(len(policies), bool), []
    for step in range(round(10 / env.dt)):
        command = (speed, 0, 0) if step * env.dt >= stand else (0, 0, 0)
        qpos, qvel = env._split(env.state)
        for i, policy in enumerate(policies):
            policy.step(LeggedState(dict(zip(env.names, qpos[i, env.qpos_index])),
                                    dict(zip(env.names, qvel[i, env.qvel_index])), qpos[i, 3:7], qvel[i, 3:6]), command)
        env.commands[:] = command
        _, _, done, _ = env.step(np.array([policy.actions for policy in policies]))
        alive &= ~done
        if step * env.dt >= 5:
            qpos, qvel = env._split(env.state)
            speeds.append(lt._quat_rotate_inverse(qpos[:, 3:7], qvel[:, :3])[:, 0])
    return np.where(alive, np.mean(speeds, axis=0), np.nan)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('out'); parser.add_argument('robot'); parser.add_argument('policy')
    parser.add_argument('--slopes', default='0,7,15'); parser.add_argument('--speeds', default='0.4,0.6')
    parser.add_argument('--cases', default='field 2 ms mpr'); parser.add_argument('--stand', type=float, default=2.)
    parser.add_argument('--delays', default='4')
    args = parser.parse_args()
    lt.template_directory = lambda robot: args.policy               # the policy's own gains
    headings = np.repeat(list(DIRECTIONS.values()), ROBOTS)
    policies = [LeggedPolicy(PolicyContract.load(args.policy), model_path=args.policy + '/policy.onnx') for _ in headings]
    rows = []
    for case in args.cases.split(','):
        for slope in map(float, args.slopes.split(',')):
            env, _ = floor_shape.environment(args.robot, slope, len(headings), case)
            for delay, speed in itertools.product(map(float, args.delays.split(',')), map(float, args.speeds.split(','))):
                result = walk(env, policies, headings, speed, args.stand, delay).reshape(-1, ROBOTS)
                row = dict(case=case, slope_deg=slope, delay_ms=delay, command=speed, falls=int(np.isnan(result).sum()))
                for direction, values in zip(DIRECTIONS, result):
                    row[direction] = [None if np.isnan(v) else round(float(v), 3) for v in values]
                rows.append(row)
                print(row, flush=True)
                Path(args.out).write_text(json.dumps(dict(robot=args.robot, policy=args.policy, rows=rows), indent=1))


if __name__ == '__main__':
    main()
