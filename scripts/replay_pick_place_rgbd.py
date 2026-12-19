#!/usr/bin/env python3
"""Replay a rejected pick/place estimate locally, without ROS or robot commands."""
import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from robot_lab_utils.rgbd_boxes import bindings, estimate_primitive, workcell_intrinsics


def replay(path, targets=None, simulator=''):
    with np.load(path, allow_pickle=False) as sample:
        binding = json.loads(sample['binding'].item())
        if targets:
            config = bindings(yaml.safe_load(targets.read_text()), allow_primitives=True,
                              simulator=simulator)[binding['object']]
            if any(binding.get(k) != config.get(k) for k in ('size_m', 'shape', 'foot_collision')):
                raise ValueError('Replay must keep the original object geometry')
            for key in ('hsv_low', 'hsv_high', 'median_rgb', 'white_foot'):
                binding[key] = config.get(key, False)
        depth = sample['depth']
        k = workcell_intrinsics(sample['k'], depth.shape[1], depth.shape[0], simulator)
        return estimate_primitive(sample['rgb'], depth, k,
                                  sample['distortion'], sample['world_from_camera'], binding)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('sample', type=Path, help='look_sample path from a pick/place receipt')
    parser.add_argument('--targets', type=Path, help='try the color settings from this world binding')
    parser.add_argument('--simulator', default='', help='appearance override in --targets')
    args = parser.parse_args()
    if args.simulator and not args.targets:
        parser.error('--simulator requires --targets')
    try:
        result = replay(args.sample, args.targets, args.simulator)
    except (KeyError, OSError, ValueError, yaml.YAMLError) as exc:
        parser.exit(1, f'RGB-D fit rejected. {exc}\n')
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
