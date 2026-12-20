"""Explicit mounted sensor settings shared by the simulator launch adapters."""
import json
import math
import xml.etree.ElementTree as ET


# wrist_camera_*: an optional second RGB-D camera (camera_model.WRIST_RGBD
# topics) on a link that moves with the arm; it needs the main camera.
_FRAMES = ('laser_link_name', 'camera_link_name', 'camera_optical_frame', 'imu_link_name',
           'wrist_camera_link_name', 'wrist_camera_optical_frame')
_INTEGERS = ('scan_samples', 'camera_width', 'camera_height', 'wrist_camera_width', 'wrist_camera_height')
_NUMBERS = ('scan_rate', 'scan_range_min', 'scan_range_max', 'camera_rate',
            'camera_horizontal_fov', 'camera_near', 'camera_far', 'wrist_camera_rate',
            'wrist_camera_horizontal_fov', 'wrist_camera_near', 'wrist_camera_far')
_WRIST_CAMERA = ('wrist_camera_link_name', 'wrist_camera_optical_frame', 'wrist_camera_width',
                 'wrist_camera_height', 'wrist_camera_rate', 'wrist_camera_horizontal_fov',
                 'wrist_camera_near', 'wrist_camera_far')


def mounted_rgbd_sensor(description):
    """Find the standard lab RGB-D sensor on its actual massive source link."""
    root=ET.fromstring(description)
    sensors=[(block.get('reference'),sensor.get('name')) for block in root.findall('gazebo')
             for sensor in block.findall('sensor')
             if sensor.get('type')=='rgbd_camera' and sensor.get('name')=='rgbd_camera']
    if len(sensors)>1:raise ValueError('The standard RGB-D bridge needs an unambiguous mounted sensor')
    return sensors[0] if sensors else None


def sensor_parameters(config, urdf=None):
    """Validate optional explicit settings; an empty block keeps legacy defaults.

    Mounted links must exist when a description is supplied. Explicit imports
    must not silently fall back to another height or pretend to have a camera.
    """
    if isinstance(config, str):
        config = json.loads(config) if config.strip() else {}
    if config is None:
        config = {}
    if not isinstance(config, dict):
        raise ValueError('sensor_config must be an object')
    unknown = set(config) - set(_FRAMES + _INTEGERS + _NUMBERS)
    if unknown:
        raise ValueError('Unknown sensor settings: ' + ', '.join(sorted(unknown)))
    params = dict(config)
    for key in _FRAMES:
        if key in params and (not isinstance(params[key], str) or not params[key]
                              or any(c.isspace() for c in params[key])):
            raise ValueError('Invalid sensor frame: ' + key)
    for key in _INTEGERS:
        if key in params and (isinstance(params[key], bool)
                              or not isinstance(params[key], int) or params[key] <= 1):
            raise ValueError('Sensor dimensions/samples must be integers above one: ' + key)
    for key in _NUMBERS:
        if key not in params:
            continue
        value = params[key]
        if isinstance(value, bool) or not isinstance(value, (int, float)) \
                or not math.isfinite(value) or value < 0:
            raise ValueError('Invalid finite sensor setting: ' + key)
        params[key] = float(value)
    for near, far in (('scan_range_min', 'scan_range_max'), ('camera_near', 'camera_far'),
                      ('wrist_camera_near', 'wrist_camera_far')):
        if near in params and far in params and not 0 < params[near] < params[far]:
            raise ValueError('Sensor clipping interval must be positive and ordered: ' + near)
    for key in ('camera_horizontal_fov', 'wrist_camera_horizontal_fov'):
        if key in params and not 0 < params[key] < math.pi:
            raise ValueError('Camera field of view must be between zero and pi')
    wrist = [key for key in _WRIST_CAMERA if key in params]
    if wrist and (len(wrist) != len(_WRIST_CAMERA) or 'camera_link_name' not in params
                  or not params['wrist_camera_rate'] > 0):
        raise ValueError('A wrist camera needs every wrist_camera_* setting, a positive rate and the main camera')
    if urdf and params:
        links = {link.get('name') for link in ET.fromstring(urdf).findall('link')}
        for key in _FRAMES:
            if key in params and params[key] not in links:
                raise ValueError('Explicit sensor frame missing from robot: ' + params[key])
    return params
