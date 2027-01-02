"""Portable differential drive for the pinned local Fetch import."""
import math
import xml.etree.ElementTree as ET

from .local_arm_bench import WHEELS, bench_model
from .sensor_config import sensor_parameters


def _fixed(root, name, parent, xyz):
    joint = ET.SubElement(root, 'joint', name=name + '_fixed', type='fixed')
    ET.SubElement(joint, 'parent', link=parent)
    ET.SubElement(joint, 'child', link=name)
    ET.SubElement(joint, 'origin', xyz=xyz)


def _support(root, name, x):
    # The import has two driven spheres but no passive pitch supports.
    # Use the same sliding-contact model as the lab's other fixed casters.
    link = ET.SubElement(root, 'link', name=name)
    inertial = ET.SubElement(link, 'inertial')
    ET.SubElement(inertial, 'mass', value='0.05')
    ET.SubElement(inertial, 'inertia', ixx='0.0000125', iyy='0.0000125', izz='0.0000125',
                  ixy='0', ixz='0', iyz='0')
    for tag in ('collision', 'visual'):
        shape = ET.SubElement(ET.SubElement(link, tag), 'geometry')
        ET.SubElement(shape, 'sphere', radius='0.025')
    _fixed(root, name, 'base_link', f'{x} 0 0.015325')
    contact = ET.SubElement(root, 'gazebo', reference=name)
    for key in ('mu1', 'mu2'):
        ET.SubElement(contact, key).text = '0.025'


def _restore_inertias(root):
    """Repair only three nonphysical tensors in the hash-pinned local import."""
    base = root.find("link[@name='base_link']")
    inertia = base.find('inertial/inertia')
    mass = float(base.find('inertial/mass').get('value'))
    height = float(base.find('collision/geometry/cylinder').get('length'))
    # Retain the source yaw inertia. For an axisymmetric body with mass
    # distributed uniformly through its height, Ixx = Iyy = Izz/2 + mh²/12.
    transverse = float(inertia.get('izz')) / 2. + mass * height**2 / 12.
    for key in ('ixx', 'iyy'):
        inertia.set(key, format(transverse, '.12g'))
    for side in ('r', 'l'):
        link = root.find(f"link[@name='{side}_gripper_finger_link']")
        mass = float(link.find('inertial/mass').get('value'))
        dimensions = list(map(float, link.find('collision/geometry/box').get('size').split()))
        moments = [mass * length**2 / 12. for length in dimensions]
        tensor = link.find('inertial/inertia')
        for key, axial in zip(('ixx', 'iyy', 'izz'), moments):
            tensor.set(key, format(sum(moments) - axial, '.12g'))


def mobile_model(model):
    """Reuse the local joint servos without the weld or the bench pedestal."""
    text, servo = bench_model('fetch', model)
    root = ET.fromstring(text)
    _restore_inertias(root)
    # Reduce the horizontal reaction on the free base during pan.
    servo['joints']['shoulder_pan_joint']['max_velocity'] = .12
    for key in ('fixed_base', 'fixed_base_height', 'mujoco_base_contact_exclusions'):
        servo.pop(key)
    servo.pop('isaac_zero_rate_brake')  # The brake requires a welded base.
    servo['mujoco_drive_hold'] = True
    # Four perfectly coplanar rigid contacts can leave both wheels
    # unloaded in Bullet. Give only the passive supports compliance.
    servo['pybullet_support_contacts'] = ['lab_front_support', 'lab_back_support']
    servo['pybullet_added_link_inertia'] = {'wrist_roll_joint': .01}
    servo['base_motion_limits'] = [.045, .08]
    servo['isaac_native_gravity_compensation'] = True
    right, left = WHEELS
    wheels = []
    for name in (left, right):
        joint = root.find(f"joint[@name='{name}']")
        child = joint.find('child').get('link')
        shape = root.find(f"link[@name='{child}']/collision/geometry/sphere")
        xyz = tuple(map(float, joint.find('origin').get('xyz').split()))
        if (joint.get('type') != 'continuous' or joint.find('axis').get('xyz') != '0 1 0'
                or joint.find('parent').get('link') != 'base_link' or shape is None):
            raise ValueError('Expected source Fetch wheel ' + name)
        limit = joint.find('limit')
        wheels.append((xyz, float(shape.get('radius')), float(limit.get('effort')), float(limit.get('velocity'))))
    (position, radius, effort, speed), other = wheels
    x, y, z = position
    if (other != ((x, -y, z), radius, effort, speed) or y <= 0 or effort <= 0
            or not math.isclose(radius - z, .009675) or .2 + .4 * y > speed * radius):
        raise ValueError('Unexpected Fetch wheel dimensions or limits')

    ET.SubElement(root, 'link', name='base_footprint')
    _fixed(root, 'base_link', 'base_footprint', f'0 0 {radius - z:.9f}')
    _support(root, 'lab_front_support', .225)
    _support(root, 'lab_back_support', -.225)
    # Source laser frame is inverted. Give the lab scan an upright REP-103 frame.
    ET.SubElement(root, 'link', name='lab_lidar')
    _fixed(root, 'lab_lidar', 'base_link', '.235 0 .2878')
    camera_frame = 'head_camera_rgb_frame'
    sensor = ET.SubElement(ET.SubElement(root, 'gazebo', reference=camera_frame),
                           'sensor', type='rgbd_camera', name='rgbd_camera')
    ET.SubElement(sensor, 'update_rate').text = '5'
    camera = ET.SubElement(sensor, 'camera')
    ET.SubElement(camera, 'horizontal_fov').text = '1.05'
    image = ET.SubElement(camera, 'image')
    for key, value in (('width', '320'), ('height', '240'), ('format', 'R8G8B8')):
        ET.SubElement(image, key).text = value
    clip = ET.SubElement(camera, 'clip')
    ET.SubElement(clip, 'near').text = '.3'
    ET.SubElement(clip, 'far').text = '8'
    text = ET.tostring(root, encoding='unicode')
    sensors = sensor_parameters(dict(laser_link_name='lab_lidar', scan_samples=640,
        scan_rate=5., scan_range_min=.1, scan_range_max=15., imu_link_name='base_link',
        camera_link_name=camera_frame, camera_optical_frame='head_camera_rgb_optical_frame',
        camera_width=320, camera_height=240, camera_rate=5., camera_horizontal_fov=1.05,
        camera_near=.3, camera_far=8.), text)
    mass = sum(float(m.get('value')) for m in root.findall('link/inertial/mass'))
    drive = dict(type='diff', left_wheel_joint=left, right_wheel_joint=right,
        wheel_radius=radius, wheel_separation=2*y, wheel_force_limit=effort,
        max_speed=.2, max_accel=.2, max_angular_speed=.4, max_angular_accel=.4,
        mujoco_wheel_velocity_gain=40., mujoco_wheel_armature=.005,
        mujoco_implicit_wheel_control=True, mujoco_preserve_fixed_root_inertia=True,
        mujoco_expected_mass_kg=mass, pybullet_explicit_massless_frames=True,
        isaac_source_friction=True)
    return text, servo, drive, sensors


def experimental_workflows(profile):
    """Offer the lab workflow stack only for locally screened mobile Fetch plants."""
    import hashlib
    import json
    from pathlib import Path
    from .local_arm_bench import REVISION

    if (profile.get('source_revision') != REVISION or not profile.get('drive_in_display')
            or profile.get('drive', {}).get('type') != 'diff'
            or not {'lidar_2d', 'rgbd_camera', 'imu'} <= set(profile.get('features', []))):
        return profile
    digest = hashlib.sha256(Path(profile['xacro']).read_bytes()).hexdigest()
    candidates = {}
    for screen in profile.get('runtime_screens', []):
        backend = screen.get('backend')
        if (backend not in ('isaac', 'mujoco', 'pybullet') or backend not in profile['supported_simulators']
                or screen.get('mode') != 'display' or screen.get('model_sha256') != digest):
            continue
        for path in screen.get('reports', []):
            try:
                report = json.loads(Path(path).read_text())
            except (OSError, ValueError, TypeError):
                continue
            if (isinstance(report, dict) and report.get('passed') is True
                    and report.get('robot') == 'asset_fetch_drive' and report.get('simulator') == backend
                    and report.get('mode') == 'display' and report.get('map') == 'nav_empty'
                    and report.get('model_sha256') == digest and report.get('source_revision') == REVISION):
                candidates[backend] = ['display', 'loc', 'slam', '3d_slam', 'nav']
                break
    if not candidates:
        return profile
    return dict(profile, experimental_modes_by_simulator=candidates,
                supported_modes_by_simulator={sim: ['display'] for sim in profile['supported_simulators']},
                default_algorithms=dict(global_planning='state_lattice_planner', local_planning='pure_pursuit'),
                notes='Mobile Fetch. Drive and arm controls screened separately in Display. '
                      'Experimental mapping and navigation require the arm at Home. '
                      'Stop navigation before moving the arm. No hardware qualification.')
