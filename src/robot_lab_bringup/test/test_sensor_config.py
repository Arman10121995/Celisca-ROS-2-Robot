"""Source sensor contracts fail loudly instead of producing a fallback sensor."""
import math

import pytest

from robot_lab_utils.sensor_config import sensor_parameters


def test_absent_configuration_preserves_legacy_defaults():
    assert sensor_parameters('') == {}
    assert sensor_parameters('{}') == {}
    assert sensor_parameters(None) == {}


def test_original_sensor_frame_and_calibration_survive_serialization():
    params = sensor_parameters('{"laser_link_name":"rplidar_link", "scan_samples":640,'
                               '"camera_horizontal_fov":1.047, "camera_near":0.3,'
                               '"camera_far":100, "camera_rate":5}',
                               '<robot name="t4"><link name="rplidar_link"/></robot>')
    assert params['scan_samples'] == 640
    assert params['laser_link_name'] == 'rplidar_link'
    assert params['camera_horizontal_fov'] == pytest.approx(1.047)
    assert isinstance(params['camera_far'], float)


@pytest.mark.parametrize('config', [
    [], {'laser_link_name': 'missing'}, {'laser_link_name': 'bad frame'},
    {'camera_optical_frame': ''}, {'scan_samples': 640.5}, {'scan_samples': True},
    {'camera_width': 1}, {'camera_rate': -1}, {'camera_rate': math.inf},
    {'camera_horizontal_fov': math.pi}, {'camera_horizontal_fov': 0},
    {'camera_near': 1, 'camera_far': 0.5},
    {'scan_range_min': 0, 'scan_range_max': 12}, {'unknown_sensor': 1},
])
def test_invalid_import_cannot_silently_advertise_a_different_sensor(config):
    with pytest.raises(ValueError):
        sensor_parameters(config, '<robot name="fixture"><link name="base"/></robot>')


WRIST = dict(camera_link_name='head', wrist_camera_link_name='gripper_cam', wrist_camera_optical_frame='gripper_cam',
             wrist_camera_width=424, wrist_camera_height=240, wrist_camera_rate=5., wrist_camera_horizontal_fov=1.518,
             wrist_camera_near=.07, wrist_camera_far=2.)
WRIST_ROBOT = '<robot name="w"><link name="head"/><link name="gripper_cam"/></robot>'


def test_a_complete_wrist_camera_is_kept_beside_the_main_camera():
    params = sensor_parameters(WRIST, WRIST_ROBOT)
    assert params['wrist_camera_width'] == 424 and params['wrist_camera_far'] == 2.


@pytest.mark.parametrize('change', [
    {'wrist_camera_far': None}, {'camera_link_name': None}, {'wrist_camera_rate': 0.},
    {'wrist_camera_near': 3.}, {'wrist_camera_horizontal_fov': math.pi}, {'wrist_camera_link_name': 'missing'},
])
def test_a_partial_or_unmounted_wrist_camera_is_refused(change):
    config = {k: v for k, v in dict(WRIST, **change).items() if v is not None}
    with pytest.raises(ValueError):
        sensor_parameters(config, WRIST_ROBOT)
