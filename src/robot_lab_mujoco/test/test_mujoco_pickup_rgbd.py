"""Both optical streams come from one snapshot and keep distinct frames."""
import math
import os
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml


@pytest.mark.parametrize('room', ['mobile_fetch_lab_f100', 'mobile_fetch_lab_f100_walled',
                                   'mobile_fetch_lab_f100_can_walled'])
def test_fetch_payload_in_second_camera(room, monkeypatch):
    os.environ.setdefault('MUJOCO_GL', 'egl')
    mj = pytest.importorskip('mujoco')
    pytest.importorskip('rclpy')
    pytest.importorskip('cv2')
    from builtin_interfaces.msg import Time
    from scipy.spatial.transform import Rotation
    import tf2_ros
    from robot_lab_mujoco.mujoco_spawner import (
        MuJoCoSpawner, _CAMERA_NAME, _PICKUP_CAMERA_NAME, _add_workcell_camera)
    from robot_lab_utils.camera_model import OAKD, PICKUP_RGBD, WORKCELL_RGBD_FRAME, vertical_fov
    from robot_lab_utils.rgbd_boxes import bindings, estimate_primitive
    from robot_lab_utils.rgbd_object_pose import pixels

    src = Path(__file__).resolve().parents[2]
    maps = src / 'robot_lab_maps'
    profile = yaml.safe_load((src / 'robot_lab_bringup/config/sim_maps.yaml').read_text())['maps'][room]
    pose = profile['pickup_rgbd']['pose']
    payload = 'fetch_can' if 'can_walled' in room else 'fetch_block'
    target = bindings(yaml.safe_load((maps / profile['pickup_rgbd']['bindings']).read_text()),
                      allow_primitives=True, simulator='mujoco')[payload]
    world = (maps / profile['mujoco']['xml_path']).read_text()
    fovy = math.degrees(vertical_fov(1.25, 320, 240))
    # Put a primary camera over an empty patch of floor to expose stream swaps.
    world = _add_workcell_camera(world, [0., 0., 1., 0., 1., 0., 0.], fovy)
    world = _add_workcell_camera(world, pose, fovy, name=_PICKUP_CAMERA_NAME)
    model = mj.MjModel.from_xml_string(world)
    assert model.camera(_CAMERA_NAME).id != model.camera(_PICKUP_CAMERA_NAME).id
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    params = dict(camera_rate=5., camera_width=320, camera_height=240, camera_horizontal_fov=1.25,
                  camera_near=.1, camera_far=8., camera_link_name=OAKD['link'],
                  camera_optical_frame=OAKD['optical_frame'])
    broadcaster = Mock()
    monkeypatch.setattr(tf2_ros, 'StaticTransformBroadcaster', lambda node: broadcaster)
    pubs = {}
    def publisher(msg_type, topic, depth):
        pubs[topic] = Mock()
        pubs[topic].get_subscription_count.return_value = 0
        return pubs[topic]

    node = SimpleNamespace(_model=model, _data=data, _workcell_camera=pose, _aux_pickup=True,
                           create_publisher=publisher, get_logger=Mock(),
                           get_parameter=lambda k: SimpleNamespace(value=params[k]))
    camera = node._camera = MuJoCoSpawner._camera_setup(node)
    optical = broadcaster.sendTransform.call_args.args[0]
    assert optical.header.frame_id == 'world' and optical.child_frame_id == WORKCELL_RGBD_FRAME
    stamp = Time(sec=12)
    try:
        MuJoCoSpawner._pub_camera(node, stamp=stamp)
        if node._camera is None:
            pytest.skip('OpenGL renderer unavailable')
        assert not pubs[PICKUP_RGBD['rgb_topic']].publish.called
        pubs[PICKUP_RGBD['rgb_topic']].get_subscription_count.return_value = 1
        MuJoCoSpawner._pub_camera(node, stamp=stamp)
        for topics, frame in ((OAKD, OAKD['optical_frame']), (PICKUP_RGBD, WORKCELL_RGBD_FRAME)):
            rgb, depth, info = [pubs[topics[k]].publish.call_args.args[0]
                                for k in ('rgb_topic', 'depth_topic', 'info_topic')]
            assert all(m.header.frame_id == frame and m.header.stamp == stamp for m in (rgb, depth, info))
        transform = np.eye(4)
        transform[:3, :3] = Rotation.from_quat([*pose[4:], pose[3]]).as_matrix()
        transform[:3, 3] = pose[:3]
        fit = estimate_primitive(pixels(rgb), pixels(depth, True), np.asarray(info.k).reshape(3, 3),
                                 np.asarray(info.d), transform, target)
        assert fit['position'] == pytest.approx(data.body(payload).xpos, abs=.002)
    finally:
        for key in ('renderer', 'depth_renderer'):
            if camera.get(key) is not None:
                camera[key].close()
