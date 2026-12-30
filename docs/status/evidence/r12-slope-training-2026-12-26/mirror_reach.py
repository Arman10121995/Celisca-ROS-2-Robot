"""How far a checkpoint is from its own mirror image, and what --mirror-samples can still teach it.

    mirror_reach.py CHECKPOINT.pt|ROBOT=POLICY_DIR ...

A deployed policy has no training noise, so ROBOT=POLICY_DIR uses the 0.3 a training would start it with.
"""
import json, sys
from pathlib import Path
import torch
from robot_lab_adapter.legged_training import LeggedTrainingEnv
from robot_lab_adapter.legged_symmetry import mirror_map
from robot_lab_adapter.ppo import PPO, read_onnx_mlp
torch.set_num_threads(1); torch.manual_seed(1)
for arg in sys.argv[1:]:
    robot, _, policy = arg.rpartition('='); p = Path(policy); layers = None
    if robot:
        layers = read_onnx_mlp(str(p / 'policy.onnx'))
        run = dict(robot=robot, hidden=[len(bias) for _, bias in layers[:-1]], normalize=False)
    else:
        run = json.loads((p.parent.parent / 'run.json').read_text())
    env = LeggedTrainingEnv(run['robot'], 'walk', 8, seed=1, threads=1)
    a = PPO(env.obs_dim, env.act_dim, 8, 24, hidden=tuple(run['hidden']), normalize=run.get('normalize', True), mirror=mirror_map(env))
    a.init_actor(layers, std=.3) if layers else a.load(p)
    m = a.model
    obs = torch.as_tensor(env.reset_all()); O, A = [], []
    for t in range(150):
        with torch.no_grad(): act = m.distribution(obs).sample()
        if t >= 50: O.append(obs); A.append(act)
        obs = torch.as_tensor(env.step(act.numpy())[0]).float()
    O, A = torch.cat(O), torch.cat(A)
    with torch.no_grad():
        d = m.distribution(O); dm = m.distribution(a.mirror_obs(O))
        lr = dm.log_prob(a.mirror_actions(A)).sum(-1) - d.log_prob(A).sum(-1)
        err = ((dm.mean - a.mirror_actions(d.mean)) ** 2).mean()
    print(p.name if layers else p.parent.parent.name + ' ' + p.name, 'error %.3f' % err, 'std %.3f' % m.log_std.exp().mean(),
          'log ratio 10/50/90', [round(float(x), 1) for x in torch.quantile(lr, torch.tensor([.1, .5, .9]))],
          'share within e^-3: %.3f' % (lr > -3).float().mean(), flush=True)
