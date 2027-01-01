# What the trainer's feet_impact term and its other terms come to, per second, for finished policies on a 15 degree
# slope: landing_cost.py POLICY_DIR...  (16 robots, 5 s at each of four commands)
import sys
import numpy as np
from pathlib import Path
from robot_lab_adapter import legged_training as lt
from robot_lab_adapter.legged_policy import LeggedPolicy, LeggedState, PolicyContract
N = 16
for d in sys.argv[1:]:
    c = PolicyContract.load(d)
    env = lt.LeggedTrainingEnv(c.source['profile'], 'walk', N, threads=1, seed=1, episode_s=1e9, sticking_contacts=True,
                               terrain='slopes', slope_deg=15)
    env.set_rewards({**env.task.rewards, 'feet_impact': 1.0, 'stepping': 5.0, 'trot': 10.0})
    policies = [LeggedPolicy(c, model_path=d + '/policy.onnx') for _ in range(N)]
    for command in ((.4, 0, 0), (.2, 0, 0), (0, 0, .5), (0, 0, 0)):
        env.reset_all()
        [p.reset() for p in policies]
        total = {}
        for step in range(300):
            env.commands[:] = command
            q, w = env._split(env.state)
            for i, p in enumerate(policies):
                p.step(LeggedState(dict(zip(env.names, q[i, env.qpos_index])), dict(zip(env.names, w[i, env.qvel_index])),
                                   q[i, 3:7], w[i, 3:6]), command)
            terms = env.step(np.array([p.actions for p in policies]))[3]['terms']
            if step >= 50:
                for name in env.task.rewards:
                    total[name] = total.get(name, 0.0) + terms.get(name, 0.0) / (250 * env.dt)
        print(Path(d).parent.name if Path(d).name == 'policy' else Path(d).name, command,
              {name: round(value, 2) for name, value in total.items() if abs(value) >= .005})
