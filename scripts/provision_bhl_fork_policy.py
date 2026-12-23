#!/usr/bin/env python3
"""Lay out the pinned firefighter-robot BHL leg policies for the humanoid policy controller (R5.3).

firefighter-robot (https://github.com/promaaa/firefighter-robot, MIT) fine-tuned
the upstream Berkeley Humanoid Lite biped policy, with a command mix that holds
turns on the spot. Its f1_v1 and f3_v1 networks keep the upstream leg contract
(45 inputs, 12 leg actions, 25 Hz, kp 20, kd 2, 6 N.m, the same default pose),
so the vendored policy_humanoid_legs.yaml describes them unchanged; the arms
hold their default pose.

  curl -L -o policy.onnx https://raw.githubusercontent.com/promaaa/firefighter-robot/<revision>/policies/f3_v1/policy.onnx
  python3 scripts/provision_bhl_fork_policy.py --policy f3_v1 --onnx policy.onnx --license LICENSE --output <dir>

Launch with ``bhl_policy_dir:=<dir>``.
"""
import argparse
import hashlib
import json
import shutil
from pathlib import Path

import yaml

UPSTREAM = 'https://github.com/promaaa/firefighter-robot'
REVISION = 'f6cc0de756dae0f1ea16f8ebd32e181d1e45244d'
SHA256 = {'f1_v1': '15b7edc94350e1ec3d572478d7096fcc26c0eb39adbc4adae6e161ac195ea859',
          'f3_v1': '49f61bd7149cd026bf07e1079916a4cadb6ef4df9e4a46bf05d7d169a7efe739'}
CONFIG = (Path(__file__).resolve().parents[1]
          / 'src/robot_lab_robots/_upstream/Berkeley-Humanoid-Lite/configs/policy_humanoid_legs.yaml')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--policy', required=True, choices=sorted(SHA256))
    parser.add_argument('--onnx', required=True, type=Path)
    parser.add_argument('--license', required=True, type=Path, help="firefighter-robot's LICENSE at the pinned revision")
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    if hashlib.sha256(args.onnx.read_bytes()).hexdigest() != SHA256[args.policy]:
        raise SystemExit('%s is not the pinned %s policy' % (args.onnx, args.policy))
    checkpoint = 'checkpoints/%s.onnx' % args.policy
    config = yaml.safe_load(CONFIG.read_text())
    config['policy_checkpoint_path'] = checkpoint
    for folder in ('configs', 'checkpoints'):
        (args.output / folder).mkdir(parents=True, exist_ok=True)
    shutil.copyfile(args.onnx, args.output / checkpoint)
    shutil.copyfile(args.license, args.output / 'LICENSE')
    # The controller loads configs/policy_humanoid.yaml, whichever joints it acts on.
    (args.output / 'configs/policy_humanoid.yaml').write_text(yaml.safe_dump(config, sort_keys=False))
    (args.output / 'source.json').write_text(json.dumps(dict(
        policy=args.policy, upstream=UPSTREAM, revision=REVISION, license='MIT',
        path='policies/%s/policy.onnx' % args.policy, onnx_sha256=SHA256[args.policy],
        config='upstream policy_humanoid_legs.yaml with this checkpoint'), indent=2) + '\n')
    print(args.output)


if __name__ == '__main__':
    main()
