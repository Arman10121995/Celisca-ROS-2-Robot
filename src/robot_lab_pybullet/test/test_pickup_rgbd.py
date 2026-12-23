"""Render the real F100 workcell target without an arm or ROS graph."""
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

pytest.importorskip('rclpy')
p = pytest.importorskip('pybullet')
pytest.importorskip('cv2')
from scipy.spatial.transform import Rotation
from robot_lab_pybullet.pybullet_spawner import _render_rgbd
from robot_lab_utils import camera_model
from robot_lab_utils.rgbd_boxes import bindings, estimate_primitive


@pytest.mark.parametrize('world', ['mobile_fetch_lab_f100', 'mobile_fetch_lab_f100_walled',
                                   'mobile_fetch_lab_f100_can_walled'])
def test_pickup_optics_recover_short_payload_top(world):
    src = Path(__file__).resolve().parents[2]
    maps = src / 'robot_lab_maps'
    profile = yaml.safe_load((src / 'robot_lab_bringup/config/sim_maps.yaml').read_text())['maps'][world]
    pickup = profile['pickup_rgbd']
    payload = 'fetch_can' if 'can_walled' in world else 'fetch_block'
    target = bindings(yaml.safe_load((maps / pickup['bindings']).read_text()), allow_primitives=True)[payload]
    sdf = ET.parse(maps / profile['gazebo']['world_path'])
    camera = dict(camera_model.OAKD, near=.1, far=8., workcell_pose=pickup['pose'])
    x, y, z, qw, qx, qy, qz = pickup['pose']
    quaternion = [qx, qy, qz, qw]
    transform = np.eye(4)
    transform[:3, :3] = Rotation.from_quat(quaternion).as_matrix()
    transform[:3, 3] = [x, y, z]
    client = p.connect(p.DIRECT)
    try:
        for name in ('pickup_table', payload):
            model = sdf.find(f".//model[@name='{name}']")
            centre = [float(v) for v in model.findtext('pose').split()[:3]]
            visual = model.find('link/visual')
            cylinder = visual.find('geometry/cylinder')
            if cylinder is not None:
                geometry = dict(shapeType=p.GEOM_CYLINDER, radius=float(cylinder.findtext('radius')),
                                length=float(cylinder.findtext('length')))
            else:
                half = [float(v)/2 for v in visual.findtext('geometry/box/size').split()]
                geometry = dict(shapeType=p.GEOM_BOX, halfExtents=half)
            rgba = [float(v) for v in visual.findtext('material/diffuse').split()]
            shape = p.createVisualShape(**geometry, rgbaColor=rgba, physicsClientId=client)
            p.createMultiBody(baseVisualShapeIndex=shape, basePosition=centre, physicsClientId=client)
        rgb, depth = _render_rgbd([x, y, z], quaternion, camera, client)
    finally:
        p.disconnect(client)
    fx, fy, cx, cy = camera_model.intrinsics(camera['width'], camera['height'], camera['horizontal_fov'],
                                              camera_model.TINY_RENDERER)
    k = np.array([[fx, 0., cx], [0., fy, cy], [0., 0., 1.]])
    pose = estimate_primitive(rgb, depth, k, np.zeros(5), transform, target)
    assert pose['position'] == pytest.approx(centre, abs=.002)
    assert set(camera_model.PICKUP_RGBD.values()).isdisjoint(camera_model.OAKD.values())
