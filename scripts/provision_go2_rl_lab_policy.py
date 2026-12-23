#!/usr/bin/env python3
"""Export the pinned go2_rl_lab MoE-CTS Go2 policy to ONNX for the legged policy controller.

go2_rl_lab (https://github.com/wty-yy/go2_rl_lab, MIT) ships a TorchScript
checkpoint that keeps its ten-frame observation history in a buffer. The
controller keeps the history itself (legged_policy.LeggedPolicy), so this
exports the same encoder and actor with the whole history as the input,
checks it against the original over sequential calls, and writes the
contract (upstream deploy/deploy_mujoco/config.yaml) in rl_sar's form.

  curl -L -o go2_moe_cts.pt \\
    https://media.githubusercontent.com/media/wty-yy/go2_rl_lab/<revision>/<checkpoint>
  python3 scripts/provision_go2_rl_lab_policy.py --checkpoint go2_moe_cts.pt --license LICENSE

Needs torch, onnx and onnxruntime.
"""
import argparse
import hashlib
import json
import shutil
from pathlib import Path

import numpy as np

UPSTREAM = 'https://github.com/wty-yy/go2_rl_lab'
REVISION = '6c95d9feef4814c25eb6536e61bb38e1d1d718d4'
CHECKPOINT = 'deploy/deploy_mujoco/exported/mixed1.3.2resume_82.5k_0.6929.pt'
CHECKPOINT_SHA256 = 'bde5210a8114aa08bb0c611e49def1482faa1b2441673e5681374c30b935e32e'
ROBOT, VARIANT, PROFILE = 'go2', 'moe_cts', 'unitree_go2'
TERM_DIMS = [3, 3, 3, 12, 12, 12]
HISTORY = 10
HEADER = '# Copyright (c) 2026 Tianyang Wu\n# SPDX-License-Identifier: MIT\n# From %s %s\n\n' % (UPSTREAM, REVISION)

BASE = '''go2:
  dt: 0.005
  decimation: 4
  num_of_dofs: 12
  wheel_indices: []
  joint_names: ["FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
                "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
                "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
                "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint"]
  joint_mapping: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]
'''
# torque_limits: the training actuator's largest torque (Y2). Its envelope is
# lower when the joint moves with the torque (Y1 20.2) and above 13.5 rad/s;
# the simulators apply one constant limit.
CONFIG = '''go2/moe_cts:
  model_name: "policy.pt"
  num_observations: 45
  observations: ["ang_vel", "gravity_vec", "commands", "dof_pos", "dof_vel", "actions"]
  observations_history: [9, 8, 7, 6, 5, 4, 3, 2, 1, 0]  # 0 is the latest observation
  observations_history_priority: "term"
  clip_obs: 100.0
  clip_actions_lower: [-100.0]
  clip_actions_upper: [100.0]
  rl_kp: [25.0]
  rl_kd: [0.5]
  action_scale: [0.25]
  ang_vel_scale: 0.25
  dof_pos_scale: 1.0
  dof_vel_scale: 0.05
  commands_scale: [0.5, 1.0, 1.0]
  torque_limits: [23.4]
  default_dof_pos: [ 0.1, 0.8, -1.5,
                    -0.1, 0.8, -1.5,
                     0.1, 1.0, -1.5,
                    -0.1, 1.0, -1.5]
'''


def sha256(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def stateless(module):
    """The checkpoint's encoder and actor on an explicit history (oldest first, per term)."""
    import torch
    latest, offset = [], 0
    for dim in TERM_DIMS:
        offset += dim * HISTORY
        latest += range(offset - dim, offset)

    class Policy(torch.nn.Module):
        def __init__(self):
            super().__init__()
            self.encoder = module.student_moe_encoder
            self.actor = module.actor
            self.register_buffer('latest', torch.tensor(latest))

        def forward(self, history):
            latent, _ = self.encoder(history)
            return self.actor(torch.cat([latent, history.index_select(1, self.latest)], -1))

    return Policy().eval()


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--checkpoint', required=True, type=Path)
    parser.add_argument('--license', required=True, type=Path, help="go2_rl_lab's LICENSE at the pinned revision")
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parents[1]
                        / 'src/robot_lab_adapter/policies/rl_sar' / (ROBOT + '_' + VARIANT))
    args = parser.parse_args()
    import onnxruntime
    import torch

    if sha256(args.checkpoint) != CHECKPOINT_SHA256:
        raise SystemExit('%s is not the pinned checkpoint' % args.checkpoint)
    module = torch.jit.load(str(args.checkpoint), map_location='cpu').eval()
    if list(module.feature_dims) != TERM_DIMS or module.history_len != HISTORY or module.state_dependent_std:
        raise SystemExit('the checkpoint does not have the expected observation layout')
    args.output.mkdir(parents=True, exist_ok=True)
    onnx_path = args.output / 'policy.onnx'
    width = sum(TERM_DIMS) * HISTORY
    torch.onnx.export(torch.jit.trace(stateless(module), torch.randn(1, width)), torch.zeros(1, width),
                      str(onnx_path), input_names=['obs'], output_names=['actions'],
                      opset_version=17, dynamo=False)
    session = onnxruntime.InferenceSession(str(onnx_path), providers=['CPUExecutionProvider'])
    rng = np.random.default_rng(0)
    module.reset()
    frames = [np.zeros(sum(TERM_DIMS), np.float32)] * HISTORY
    edges = np.cumsum([0] + TERM_DIMS)
    worst = 0.0
    for _ in range(40):
        frame = rng.normal(0, 1, sum(TERM_DIMS)).astype(np.float32)
        frames = frames[1:] + [frame]
        history = np.concatenate([f[a:b] for a, b in zip(edges, edges[1:]) for f in frames])
        with torch.inference_mode():
            expected = module(torch.from_numpy(frame)[None]).numpy()
        worst = max(worst, float(np.abs(expected - session.run(None, {'obs': history[None]})[0]).max()))
    if worst > 1e-4:
        raise SystemExit('ONNX differs from TorchScript by %g' % worst)
    (args.output / 'base.yaml').write_text(HEADER + BASE)
    (args.output / 'config.yaml').write_text(HEADER + CONFIG)
    shutil.copyfile(args.license, args.output / 'LICENSE')
    source = dict(robot=ROBOT, variant=VARIANT, profile=PROFILE, upstream=UPSTREAM, revision=REVISION,
                  license='MIT', torchscript=CHECKPOINT, torchscript_sha256=CHECKPOINT_SHA256,
                  onnx_sha256=sha256(onnx_path), input_width=width, max_onnx_torch_difference=worst)
    (args.output / 'source.json').write_text(json.dumps(source, indent=2) + '\n')
    print('%s (input %d, max diff %.2e)' % (args.output, width, worst))


if __name__ == '__main__':
    main()
