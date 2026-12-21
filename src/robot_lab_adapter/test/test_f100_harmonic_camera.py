"""Sensor relay contracts for the isolated Harmonic process."""
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip('rclpy')
from robot_lab_adapter.gz_f100_camera import PickupCamera, ros_image
from robot_lab_utils.camera_model import OAKD, WORKCELL_RGBD_FRAME


@pytest.mark.parametrize('depth', [True, False])
def test_native_stamp_pixels_and_geometry(depth, monkeypatch):
    # The native bridge runs under python -s for Harmonic's system protobuf.
    # Do not import its descriptors into a user-site pytest process.
    gz = SimpleNamespace(R_FLOAT32=13, RGB_INT8=3)
    monkeypatch.setitem(sys.modules, 'gz.msgs10.image_pb2', gz)
    width, height = OAKD['width'], OAKD['height']
    step = (4 if depth else 3) * width
    data = bytes(range(256)) * (step * height // 256)
    frame = SimpleNamespace(width=width, height=height, step=step, data=data,
                            pixel_format_type=gz.R_FLOAT32 if depth else gz.RGB_INT8,
                            header=SimpleNamespace(stamp=SimpleNamespace(sec=42, nsec=123456789)))
    image = ros_image(frame, depth=depth)
    assert image.header.frame_id == WORKCELL_RGBD_FRAME
    assert (image.header.stamp.sec, image.header.stamp.nanosec) == (42, 123456789)
    assert image.encoding == ('32FC1' if depth else 'rgb8')
    assert image.step == step and bytes(image.data) == data
    with pytest.raises(ValueError):
        ros_image(frame, depth=not depth)
    frame.data = data[:-1]
    with pytest.raises(ValueError):
        ros_image(frame, depth=depth)


def test_native_subscriptions_follow_preview_and_pick_demand():
    node = SimpleNamespace(gz=Mock(), rgb=Mock(), depth=Mock(), info=Mock(),
                           image_type=Mock(), streams={'color': Mock(), 'depth': Mock()}, active=set())
    node.disconnect = lambda: PickupCamera.disconnect(node)
    for pub in (node.rgb, node.depth, node.info):
        pub.get_subscription_count.return_value = 0
    PickupCamera.update_demand(node)
    node.gz.subscribe.assert_not_called()
    node.rgb.get_subscription_count.return_value = 1
    PickupCamera.update_demand(node)
    node.depth.get_subscription_count.return_value = 1
    node.rgb.get_subscription_count.return_value = 0
    PickupCamera.update_demand(node)
    assert node.gz.subscribe.call_count == 2 and node.active == set(node.streams)
    node.depth.get_subscription_count.return_value = 0
    PickupCamera.update_demand(node)
    assert not node.active and node.gz.unsubscribe.call_count == 2
