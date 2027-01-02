#!/usr/bin/env python3
"""walk_probe.py's commands on the launch's MuJoCo plant, as the reference for law_probe.py. Offline, no ROS.

    mujoco_reference.py OUT.json ROBOT=POLICY_DIR...

Flat, 10 and 15 degrees uphill and 10 degrees downhill (written -10); four robots per command, whose starts differ
slightly. Targets reach the joints without delay, as in walk_probe.py. Body-frame means from 3 to 7 s.
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
sys.path[:0] = [str(Path(__file__).resolve().parents[1]/name) for name in
                ('r12-heightfield-feet-2027-01-01', 'r12-pybullet-walking-2027-01-01')]
import floor_shape
from robot_lab_adapter import legged_training as lt
from robot_lab_adapter.legged_policy import LeggedPolicy, LeggedState, PolicyContract

COMMANDS = [(0, 0, 0), (.4, 0, 0), (.6, 0, 0), (-.3, 0, 0), (0, .3, 0), (0, 0, .5), (.4, 0, .4)]
ROBOTS = 4


def run(env, policies, heading, commands):
    env.rng = np.random.default_rng(5)
    env.reset_all()
    qpos, _ = env._split(env.state)
    qpos[:, 3:7] = (math.cos(heading/2), 0, 0, math.sin(heading/2))
    env.max_latency_substeps = 0
    env.latency[:] = 0
    env.last_targets = env._targets()
    for policy in policies:
        policy.reset()
    alive, rows = np.ones(len(policies), bool), []
    for step in range(round(7/env.dt)):
        asked = commands if step*env.dt >= 1 else np.zeros_like(commands)
        qpos, qvel = env._split(env.state)
        for i, policy in enumerate(policies):
            policy.step(LeggedState(dict(zip(env.names, qpos[i, env.qpos_index])),
                                    dict(zip(env.names, qvel[i, env.qvel_index])), qpos[i, 3:7], qvel[i, 3:6]),
                        tuple(asked[i]))
        env.commands[:] = asked
        _, _, done, _ = env.step(np.array([policy.actions for policy in policies]))
        alive &= ~done
        if step*env.dt >= 3:
            qpos, qvel = env._split(env.state)
            rows.append(np.c_[lt._quat_rotate_inverse(qpos[:, 3:7], qvel[:, :3])[:, :2], qvel[:, 5]])
    return np.mean(rows, axis=0), alive


if __name__ == '__main__':
    out, *pairs = sys.argv[1:]
    commands = np.repeat(np.array(COMMANDS, float), ROBOTS, axis=0)
    report = []
    for robot, directory in (pair.split('=') for pair in pairs):
        lt.template_directory = lambda _: directory                 # the policy's own gains
        contract = PolicyContract.load(directory)
        policies = [LeggedPolicy(contract, model_path=str(Path(directory)/'policy.onnx')) for _ in commands]
        for slope in (0, 10, 15, -10):
            env, _ = floor_shape.environment(robot, float(abs(slope)), len(commands), 'field 2 ms mpr')
            mean, alive = run(env, policies, math.pi if slope < 0 else 0., commands)
            for i, command in enumerate(COMMANDS):
                part = slice(i*ROBOTS, (i+1)*ROBOTS)
                report.append(dict(policy=Path(directory).name, slope_deg=slope, command=command, falls=int((~alive[part]).sum()),
                                   mean=[round(float(x), 3) for x in mean[part].mean(axis=0)]))
                print(report[-1], flush=True)
        Path(out).write_text(json.dumps(report, indent=1)+'\n')
