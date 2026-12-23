#!/usr/bin/env python3
"""Velocity tracking of the installed MuJoCo Playground policies, without ROS.

Each phase starts from a reset: 2 s of zero command, then the command for
--seconds. Speeds are the mean in the heading frame over the second half.
"""
import argparse
import json
import math
from pathlib import Path

import mujoco
import numpy as np
import yaml

from robot_lab_mujoco.playground_policy import NativePlaygroundPolicy

INSTALLED = Path('/workspace/molar/robot_lab_runtime/external_assets/installed/robots.yaml')
PHASES = dict(stand=(0, 0, 0), slow=(.25, 0, 0), forward=(.5, 0, 0), fast=(1., 0, 0), reverse=(-.4, 0, 0),
              left=(0, .3, 0), right=(0, -.3, 0), turn_left=(0, 0, .5), turn_right=(0, 0, -.5), arc=(.4, 0, .4))


def yaw(q):
    return math.atan2(2 * (q[0]*q[3] + q[1]*q[2]), 1 - 2 * (q[2]**2 + q[3]**2))


def run(profile, command, seconds):
    spec = mujoco.MjSpec.from_file(profile['native_mjcf'])
    # The floor a lab world has: contype and conaffinity 1, friction 1.
    spec.worldbody.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, .05], friction=[1, .005, .0001])
    return run_model(spec.compile(), profile, command, seconds)


def run_model(model, profile, command, seconds):
    home = mujoco.MjModel.from_xml_path(profile['native_mjcf']).key_qpos[0]
    data = mujoco.MjData(model)
    data.qpos[:] = home
    policy = NativePlaygroundPolicy(model, data, profile['locomotion_policy_config'], profile['native_mjcf'])
    data.qpos[policy.qpos] = policy.nominal
    mujoco.mj_forward(model, data)
    speeds, heights, fell = [], [], None
    for step in range(int((2 + seconds) / policy.dt)):
        if step % policy.decimation == 0:
            policy.receive(*(command if data.time >= 2 else (0, 0, 0)))
        policy.before_step()
        mujoco.mj_step(model, data)
        policy.after_step()
        if policy.fault and fell is None:
            fell = round(data.time, 2)
            break
        if data.time >= 2 + seconds / 2:
            heading, v = yaw(data.qpos[3:7]), data.qvel
            speeds.append([math.cos(heading)*v[0] + math.sin(heading)*v[1],
                           -math.sin(heading)*v[0] + math.cos(heading)*v[1], v[5]])
            heights.append(data.qpos[2])
    mean = np.mean(speeds, axis=0).round(3).tolist() if speeds else None
    return dict(command=list(command), fell_at_s=fell, fault=policy.fault, mean=mean,
                height_m=[round(min(heights), 3), round(max(heights), 3)] if heights else None,
                end=[round(float(x), 3) for x in (*data.qpos[:2], yaw(data.qpos[3:7]))])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robots', nargs='+', default=['apollo', 'berkeley_humanoid', 'go1', 'g1', 'booster_t1'])
    parser.add_argument('--seconds', type=float, default=10.)
    parser.add_argument('--phases', nargs='+', default=list(PHASES), choices=PHASES)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    profiles = yaml.safe_load(INSTALLED.read_text())['robots']
    report = {}
    for robot in args.robots:
        report[robot] = {}
        for phase in args.phases:
            result = report[robot][phase] = run(profiles['policy_playground_' + robot], PHASES[phase], args.seconds)
            print('%-18s %-10s cmd %-15s mean %-24s h %s fell %s' % (robot, phase, result['command'], result['mean'],
                  result['height_m'], result['fell_at_s']), flush=True)
    if args.output:
        args.output.write_text(json.dumps(dict(seconds=args.seconds, robots=report), indent=1) + '\n')
    return any(result['fell_at_s'] for phases in report.values() for result in phases.values())


if __name__ == '__main__':
    raise SystemExit(main())
