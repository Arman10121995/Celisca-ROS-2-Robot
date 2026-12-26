"""NASA Valkyrie's lab servos match the shared rule and its feet hang clear of the floor."""
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
import yaml

from robot_lab_utils.urdf_articulation import URDFArticulation
from robot_lab_utils.urdf_base import mount_to_world
from robot_lab_utils.urdf_lab_servos import lab_servo_articulation

NAME = 'asset_val_description_valkyrie_sim'
OVERLAYS = Path(__file__).resolve().parents[2] / 'robot_lab_robots/config/installed_overlays.yaml'
MODEL = (Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))
         / 'external_assets/models' / NAME / '24b61c71c07e831a55c5bac1e8d3e2ee83ff9b99/model.urdf')


@pytest.fixture
def overlay():
    if not OVERLAYS.is_file() or not MODEL.is_file():
        pytest.skip('Valkyrie source or overlay not available')
    return yaml.safe_load(OVERLAYS.read_text())['robots'][NAME]['articulation'], MODEL.read_text()


def test_every_limited_joint_has_the_shared_servo(overlay, tmp_path):
    config, text = overlay
    rule = lab_servo_articulation(text, idle_joints=['hokuyo_joint'])
    assert config['joints'] == rule['joints'] and config['home'] == rule['home']
    assert len(config['joints']) == 58 and 'hokuyo_joint' not in config['joints']
    mounted = mount_to_world(text, config['fixed_base_height'])
    path = tmp_path / 'valkyrie.urdf'
    path.write_text(mounted)
    URDFArticulation(config, mounted, path)


def test_the_feet_hang_clear_of_the_floor(overlay):
    config, text = overlay
    joints = {j.find('child').get('link'): j for j in ET.fromstring(text).findall('joint')}
    for foot in ('leftFoot', 'rightFoot'):
        drop, link = 0., foot
        while link in joints:                    # every leg origin is unrotated at the zero pose
            origin = joints[link].find('origin')
            assert all(abs(float(v)) < 1e-6 for v in origin.get('rpy', '0 0 0').split())
            drop += float(origin.get('xyz').split()[2])
            link = joints[link].find('parent').get('link')
        assert link == 'pelvis' and config['fixed_base_height'] + drop > .25
