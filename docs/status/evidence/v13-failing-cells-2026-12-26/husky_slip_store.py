"""Make a runtime root whose Husky has the given sideways wheel slip: STORE_ROOT NEW_ROOT SLIP

Everything else in the new root is a link to the real one, so the installed
robot and every other asset stay as they are.
"""
import os, sys, yaml, xml.etree.ElementTree as ET
from pathlib import Path

WHEELS = {side + '_wheel' for side in ('front_left', 'front_right', 'rear_left', 'rear_right')}


def link_children(source, target, skip):
    target.mkdir()
    for child in source.iterdir():
        if child.name != skip:
            (target / child.name).symlink_to(child)


def main():
    store, new, slip = Path(sys.argv[1]).resolve(), Path(sys.argv[2]), float(sys.argv[3])
    link_children(store, new, 'external_assets')
    link_children(store / 'external_assets', new / 'external_assets', 'installed')
    link_children(store / 'external_assets/installed', new / 'external_assets/installed', 'robots.yaml')
    robots = yaml.safe_load((store / 'external_assets/installed/robots.yaml').read_text())
    husky = robots['robots']['asset_husky']
    model = Path(husky['xacro'])
    tree = ET.parse(model)
    changed = 0
    for block in tree.getroot().findall('gazebo'):
        if block.get('reference') in WHEELS and block.find('mu1') is not None:
            # A plain <slip2> lands on the link; the nested form reaches the wheel's contact surface.
            node = block
            for tag in ('collision', 'surface', 'friction', 'ode', 'slip2'):
                node = ET.SubElement(node, tag)
            node.text = repr(slip)
            changed += 1
    assert changed == 4, changed
    husky['xacro'] = str(new.resolve() / 'husky-slip.urdf')
    tree.write(husky['xacro'])
    (new / 'external_assets/installed/robots.yaml').write_text(yaml.safe_dump(robots, sort_keys=False))


main()
