#!/usr/bin/env python3
"""The same tracking check on MuJoCo Playground's own flat scene (its floor, contact pairs and options)."""
import argparse
import json
from pathlib import Path
import shutil
import tempfile
import xml.etree.ElementTree as ET

import mujoco
import yaml

import track


def vendor_scene(profile, folder):
    """The unmodified scene; only the mesh paths change, to the pinned Menagerie checkout."""
    manifest = yaml.safe_load(Path(profile['locomotion_policy_config']).read_text())
    source = Path(manifest['vendor_model'])
    installed = {item.get('name') or Path(item.get('file')).stem: item.get('file')
                 for item in ET.parse(profile['native_mjcf']).getroot().findall('asset/*[@file]')}
    for path in source.parent.glob('*.xml'):
        shutil.copy(path, folder)
    robot = ET.parse(folder/source.name)
    for name in ('meshdir', 'texturedir'):
        robot.getroot().find('compiler').attrib.pop(name, None)
    for item in robot.getroot().findall('asset/*[@file]'):
        item.set('file', installed[item.get('name') or Path(item.get('file')).stem])
    robot.write(folder/source.name)
    return folder/'scene_mjx_feetonly_flat_terrain.xml'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--robots', nargs='+', default=['g1', 'go1'])
    parser.add_argument('--seconds', type=float, default=10.)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    profiles = yaml.safe_load(track.INSTALLED.read_text())['robots']
    report = {}
    for robot in args.robots:
        profile = profiles['policy_playground_' + robot]
        with tempfile.TemporaryDirectory() as folder:
            scene = vendor_scene(profile, Path(folder))
            report[robot] = {}
            for phase, command in track.PHASES.items():
                model = mujoco.MjModel.from_xml_path(str(scene))
                result = report[robot][phase] = track.run_model(model, profile, command, args.seconds)
                print('%-6s %-10s cmd %-15s mean %-24s fell %s' % (robot, phase, result['command'], result['mean'],
                      result['fell_at_s']), flush=True)
    if args.output:
        args.output.write_text(json.dumps(dict(seconds=args.seconds, robots=report), indent=1) + '\n')


if __name__ == '__main__':
    main()
