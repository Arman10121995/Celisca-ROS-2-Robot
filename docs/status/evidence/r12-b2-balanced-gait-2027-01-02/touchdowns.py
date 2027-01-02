#!/usr/bin/env python3
"""Every touchdown of a walking policy at the physics step, next to what the trainer's feet_impact term samples.

    touchdowns.py ROBOT POLICY_DIR... [--slopes 0,15] [--speeds 0.4,0.6] [--case "field 2 ms mpr"] [--delay 4]

Ground, starts, delay and policy code are uphill.py's (2 ms physics and 4 ms delay unless told otherwise). A touchdown is a foot's first
contact after at least 20 ms in the air. Impact is its downward speed in the last physics step before; sampled is its
downward speed at the end of the policy step before, which is what the reward charges. Press is the fastest downward
speed between touchdown and lift-off, and where in the stance it comes. Slip is the horizontal speed of feet that carry
at least a tenth of the weight. Each as 50 / 90 / 99 % in m/s, over the last 5 of 10 s. One thread.
"""
import argparse, itertools, sys
from pathlib import Path
import numpy as np
from mujoco import rollout
E = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(E / 'r12-uphill-2027-01-02'), str(E / 'r12-heightfield-feet-2027-01-01')]
import floor_shape, uphill
from robot_lab_adapter import legged_training as lt
from robot_lab_adapter.legged_policy import LeggedPolicy, PolicyContract

original, record = rollout.rollout, []


def recording(*args, **kwargs):
    states, sensors = original(*args, **kwargs)
    record.append(sensors.copy())
    return states, sensors


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('robot'); parser.add_argument('policies', nargs='+')
    parser.add_argument('--slopes', default='0,15'); parser.add_argument('--speeds', default='0.4,0.6')
    parser.add_argument('--case', default='field 2 ms mpr'); parser.add_argument('--delay', type=float, default=4.)
    args = parser.parse_args()
    rollout.rollout = recording
    headings = np.repeat(list(uphill.DIRECTIONS.values()), uphill.ROBOTS)
    for folder in args.policies:
        lt.template_directory = lambda robot: folder
        policies = [LeggedPolicy(PolicyContract.load(folder), model_path=folder + '/policy.onnx') for _ in headings]
        print(folder)
        for slope in map(float, args.slopes.split(',')):
            env, _ = floor_shape.environment(args.robot, slope, len(headings), args.case)
            n, air, weight = env.contract.decimation, round(.02 / env.contract.dt), env.model.body_mass.sum() * 9.81
            for speed in map(float, args.speeds.split(',')):
                record.clear()
                trunk = uphill.walk(env, policies, headings, speed, 2., args.delay)
                data = np.concatenate(record[len(record) // 2:], axis=1)            # robot, time, sensor
                force = data[:, :, env.sensor_touch]
                velocity = data[:, :, env.sensor_foot_velocity]
                for d, name in enumerate(uphill.DIRECTIONS):
                    impact, sampled, press, when, slip, long = [], [], [], [], [], []
                    for robot, foot in itertools.product(range(d * uphill.ROBOTS, (d + 1) * uphill.ROBOTS), range(env.num_feet)):
                        f, v = force[robot, :, foot], velocity[robot, :, foot]
                        slip.extend(np.linalg.norm(v[f > weight / 10, :2], axis=1))
                        edges = np.flatnonzero((f[1:] > 1) & (f[:-1] <= 1)) + 1
                        for t, following in zip(edges, edges[1:]):
                            if t > n and (f[t - air:t] <= 1).all():
                                impact.append(-v[t - 1, 2])
                                sampled.append(-v[t // n * n - 1, 2])
                                stance = np.flatnonzero(f[t:following] > 1)[-1] + 1
                                long.append(stance * env.contract.dt)
                                press.append(-v[t:t + stance, 2].min())
                                when.append(v[t:t + stance, 2].argmin() / stance)
                    q = lambda x: ' / '.join(f'{p:.2f}' for p in np.percentile(x, (50, 90, 99)))
                    print(f'  {slope:g} deg {name:6} {speed} m/s: trunk {np.nanmean(trunk.reshape(-1, uphill.ROBOTS)[d]):.2f}, '
                          f'{len(impact) / (len(data[0]) * env.contract.dt) / uphill.ROBOTS / env.num_feet:.1f} touchdowns/s per foot, '
                          f'impact {q(impact)}, sampled {q(sampled)}, fastest press in stance {q(press)} at {np.median(when):.2f} of '
                          f'{np.median(long):.2f} s, peak force {np.percentile(force[d * uphill.ROBOTS:(d + 1) * uphill.ROBOTS].max(axis=2), 99) / weight:.1f} '
                          f'weights, horizontal slip {q(slip)}', flush=True)


if __name__ == '__main__':
    main()
