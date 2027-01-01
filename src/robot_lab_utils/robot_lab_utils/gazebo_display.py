"""Gazebo systems a robot needs to be displayed like in the other backends.

PyBullet, MuJoCo and Isaac publish ``/joint_states`` for every robot they
load.  Gazebo only does so through a controller: robots with a
``<ros2_control>`` block get it from ``joint_state_broadcaster``, while every
other robot (the Unitree and Berkeley Humanoid Lite descriptions) spawned
with no joint state at all, so RViz showed its links unplaced.  This module
adds, by editing the URDF text before it is spawned:

* the Gazebo ``JointStatePublisher`` system, for robots without
  ``<ros2_control>``, bridged to ``/joint_states`` by the launch file;
* optionally a ``JointPositionController`` per movable joint holding it at
  its spawn angle (zero, the URDF rest pose) through velocity commands,
  the Gazebo counterpart of the display hold in the other backends. Given
  the spawned model name, each controller listens on
  ``hold_command_topic(model, joint)``, a name ROS can bridge (Gazebo's
  default ``.../joint/<j>/0/cmd_pos`` has a token starting with a digit),
  and mimic joints get a controller too: Gazebo does not enforce
  ``<mimic>``, so the URDF articulation relay drives them as couplings;
* ``robot_lab::CoupledJoints`` instead of those controllers for joints one
  motor drives together (``mechanical_groups``), so opposed fingers cannot
  carry a held object sideways or let it swing (``gazebo_grip_torsion``),
  and for every position joint of contracts that ask for it
  (``gazebo_smooth_servo``).

``balance_inertias`` repairs link inertias Gazebo would refuse,
``box_collisions`` replaces finely meshed finger pads that stall its solver, and
``wheel_slip`` lets skid-steer tires slip sideways, so the robot turns about its centre.

Pure Python; the plugin blocks are inserted as text so the rest of the
description is passed through byte for byte.
"""
import re
import xml.etree.ElementTree as ET

import numpy as np

JOINT_STATE_PUBLISHER = (
    '<gazebo><plugin filename="ignition-gazebo-joint-state-publisher-system" '
    'name="ignition::gazebo::systems::JointStatePublisher"/></gazebo>')

# Velocity servo gain (1/s) of the display hold: the joint velocity command
# is gain * (target - angle), applied within the joint's effort limit.
HOLD_GAIN = 20.0
HOLD_MAX_SPEED = 5.0  # rad/s
COUPLED_SPEED_FACTOR = 2.0  # coupled servo speed limit over the contract's rate limit
INERTIA_MARGIN = 1e-8  # relative: a repaired inertia stays valid after rounding
COUPLED_STOP_MARGIN = 0.0005  # m or rad: coupled joints are not commanded onto their stops


def joint_state_topic(world_name, model_name):
    """Gazebo topic the JointStatePublisher system publishes on."""
    return "/world/%s/model/%s/joint_state" % (world_name, model_name)


def hold_command_topic(model_name, joint_name):
    """Topic (valid in Gazebo and ROS) on which a joint's display hold takes its position target."""
    def token(text):
        text = re.sub(r'[^A-Za-z0-9_]', '_', text)
        return text if text[:1].isalpha() else 'j' + text
    return '/model/%s/joint/%s/cmd_pos' % (token(model_name), token(joint_name))


def has_ros2_control(urdf_text):
    try:
        return ET.fromstring(urdf_text).find("ros2_control") is not None
    except ET.ParseError:
        return False


def holdable_joints(urdf_text, include_mimic=False):
    """Movable joints of a URDF (without mimic joints unless asked), in document order."""
    try:
        root = ET.fromstring(urdf_text)
    except ET.ParseError:
        return []
    return [joint.get("name") for joint in root.findall("joint")
            if joint.get("type") in ("revolute", "continuous", "prismatic")
            and (include_mimic or joint.find("mimic") is None) and joint.get("name")]


def mechanical_groups(articulation):
    """Joints one motor drives together: ``{driver: dict(max_speed, followers={joint: (multiplier, offset)})}``.

    Only for contracts that ask for it (``gazebo_mechanical_coupling``); the
    speed limit leaves the contract's own rate limit in charge.
    ``gazebo_symmetric_grip`` does the same for two ``grip_joints`` that stay
    separate channels of the contract, as on PyBullet and Isaac: the group
    follows the first one's reference.

    ``gazebo_smooth_servo`` adds the other position joints as groups of one.
    Fortress's JointPositionController ignores its gains with
    ``use_velocity_commands`` and closes the whole error in one step, so
    references at 50 Hz kick the arm 50 times a second and shake a held part.

    ``gazebo_grip_torsion`` (m) gives each pair of coupled fingers the torsional
    friction DART's contacts lack; see ``systems/grip_torsion.hh``. Fingers close
    towards lower positions unless ``gazebo_grip_closes_up`` says otherwise.
    A linkage gripper (one driver, any number of followers) names its pads in
    ``gazebo_grip_pads``: ``links`` and the closing ``axis`` in the first one's
    frame. Its closing direction and pad force come from ``grip_aperture``.

    ``gazebo_contract_effort`` limits coupled joints to their driver's
    contract effort. The servo otherwise uses the source ``<limit>``, and
    1000 N m on a gripper's knuckle presses its pads into the part.

    A driver the contract does not start at zero (``URDFArticulation.
    spawn_positions``) gets its ``initial`` position.
    """
    articulation = articulation or {}
    groups = {}
    couplings = articulation.get('couplings') or {} if articulation.get('gazebo_mechanical_coupling') else {}
    for name, coupling in couplings.items():
        if coupling.get('mechanical') and not coupling.get('passive'):
            driver = coupling['joint']
            group = groups.setdefault(driver, dict(
                max_speed=COUPLED_SPEED_FACTOR * float(articulation['joints'][driver]['max_velocity']), followers={}))
            group['followers'][name] = (float(coupling.get('multiplier', 1.)), float(coupling.get('offset', 0.)))
    if articulation.get('gazebo_symmetric_grip'):
        grip = articulation.get('grip_joints') or ()
        if (len(set(grip)) != 2 or len(grip) != 2 or articulation['joints'][grip[0]] != articulation['joints'][grip[1]]
                or any(name in groups or name in couplings for name in grip)):
            raise ValueError('gazebo_symmetric_grip needs two matching, uncoupled grip_joints')
        groups[grip[0]] = dict(max_speed=COUPLED_SPEED_FACTOR * float(articulation['joints'][grip[0]]['max_velocity']),
                               followers={grip[1]: (1., 0.)})
    if articulation.get('gazebo_grip_torsion') is not None:
        torsion = float(articulation['gazebo_grip_torsion'])
        pads = articulation.get('gazebo_grip_pads')
        if not 0. < torsion < .1 or (len(groups) != 1 if pads else
                                     {len(group['followers']) for group in groups.values()} != {1}):
            raise ValueError('gazebo_grip_torsion needs a coefficient in metres and pairs of coupled fingers'
                             ' or one linkage gripper with gazebo_grip_pads')
        for driver, group in groups.items():
            group['grip_torsion'] = torsion
            if articulation.get('gazebo_grip_closes_up'):
                group['grip_closing'] = 1
            if pads:
                group.update(_linkage_pads(articulation, driver, pads))
    if articulation.get('gazebo_contract_effort'):
        if not groups:
            raise ValueError('gazebo_contract_effort needs coupled joints')
        for driver, group in groups.items():
            group['effort'] = float(articulation['joints'][driver]['effort'])
    if articulation.get('gazebo_smooth_servo'):
        driven = {name for driver, group in groups.items() for name in (driver, *group['followers'])}
        for name, spec in articulation['joints'].items():
            if name not in driven and spec['mode'] == 'position':
                groups[name] = dict(max_speed=COUPLED_SPEED_FACTOR * float(spec['max_velocity']), followers={})
    home = articulation.get('home') or {}
    for name, group in groups.items():
        lower, upper = (float(articulation['joints'][name].get(k, 0.)) for k in ('lower', 'upper'))
        if not lower <= 0. <= upper or (articulation.get('spawn_at_home') and name in home):
            group['initial'] = min(max(float(home.get(name, lower)), lower), upper)
    return groups


def balance_inertias(urdf_text):
    """``(urdf_text, {link: added kg m^2})`` with inertias no rigid body can have made valid.

    Gazebo refuses a whole robot when one link's principal moments break the
    triangle inequality, as the published Franka FER's fer_link4 does by 9 %.
    The same moment is added about every axis, the least that satisfies it.
    Text without such a link is returned unchanged.
    """
    try:
        root = ET.fromstring(urdf_text)
    except ET.ParseError:
        return urdf_text, {}
    added = {}
    for link in root.findall('link'):
        inertia = link.find('inertial/inertia')
        if inertia is None:
            continue
        xx, yy, zz, xy, xz, yz = (float(inertia.get(k, 0.)) for k in ('ixx', 'iyy', 'izz', 'ixy', 'ixz', 'iyz'))
        low, middle, high = np.linalg.eigvalsh([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])
        lack = high - low - middle
        if low <= 0. or lack <= 1e-12 * high:
            continue
        lack += INERTIA_MARGIN * high
        for key, value in (('ixx', xx), ('iyy', yy), ('izz', zz)):
            inertia.set(key, '%.10g' % (value + lack))
        added[link.get('name')] = float(lack)
    return (ET.tostring(root, encoding='unicode') if added else urdf_text), added


def box_collisions(urdf_text, links, resolve_mesh=lambda uri: uri):
    """URDF text whose *links* collide as the bounding boxes of their meshes.

    A flat pad cut into dozens of triangles gives DART a contact point for
    each, and one grasp then slows Gazebo until the arm's feedback is stale
    (the YuMi, ``gazebo_box_collisions``; Isaac: ``isaac_box_collisions``). Boxes are aligned with the mesh, so
    a pad lying in a mesh plane stays where it is. Visuals are untouched.
    """
    if not links:
        return urdf_text
    from .sim_frames import rotate
    from .urdf_extent import _local_points, _origin
    root = ET.fromstring(urdf_text)
    for name in links:
        link = next((link for link in root.findall('link') if link.get('name') == name), None)
        meshes = [] if link is None else [c for c in link.findall('collision') if c.find('geometry/mesh') is not None]
        if not meshes:
            raise ValueError('box collisions: %s has no mesh collision' % name)
        for collision in meshes:
            geometry = collision.find('geometry')
            points = np.asarray(_local_points(geometry, resolve_mesh)[0], dtype=float)
            if not len(points):
                raise ValueError('box collisions: cannot read the mesh of %s' % name)
            low, high = points.min(axis=0), points.max(axis=0)
            position, quaternion = _origin(collision)
            centre = np.add(position, rotate(tuple((low + high) / 2.), quaternion))
            origin = collision.find('origin')
            if origin is None:
                origin = ET.SubElement(collision, 'origin')
            origin.set('xyz', ' '.join('%.10g' % v for v in centre))
            geometry.clear()
            ET.SubElement(geometry, 'box', size=' '.join('%.10g' % v for v in high - low))
    return ET.tostring(root, encoding='unicode')


def wheel_slip(urdf_text, joints, slip):
    """URDF text whose wheels (the child links of *joints*) slip sideways by *slip* (m/s per N).

    DART limits the friction of each axis on its own: four scrubbing tires push
    equally hard, and the robot turns about a point near its rear axle instead
    of its centre (``gazebo_wheel_slip``, measured with the Husky 2026-12-31).
    """
    if not joints:
        return urdf_text
    slip = float(slip)
    if not 0. < slip < 1.:
        raise ValueError('gazebo_wheel_slip needs a value between 0 and 1')
    root = ET.fromstring(urdf_text)
    wheels = {joint.get('name'): joint.find('child').get('link') for joint in root.findall('joint')
              if joint.find('child') is not None}
    for name in joints:
        if name not in wheels:
            raise ValueError('gazebo_wheel_slip: the robot has no wheel joint ' + name)
        blocks = [b for b in root.findall('gazebo') if b.get('reference') == wheels[name]]
        node = next((b for b in blocks if b.find('mu1') is not None), None)
        if node is None:
            node = ET.SubElement(root, 'gazebo', reference=wheels[name])
        # A plain <slip2> would land on the link instead of the contact surface.
        for tag in ('collision', 'surface', 'friction', 'ode', 'slip2'):
            node = ET.SubElement(node, tag)
        node.text = '%.10g' % slip
    return ET.tostring(root, encoding='unicode')


def _linkage_pads(articulation, driver, pads):
    """Pad links, closing axis and direction, and the least pad force (N) of a linkage gripper.

    By virtual work the pads press with the driver's effort over the change of
    the gap per radian; its steepest part gives the least force.
    """
    links, axis = list(pads['links']), [float(v) for v in pads['axis']]
    samples = np.asarray((articulation.get('grip_aperture') or {}).get(driver) or [], dtype=float)
    slopes = np.diff(samples[:, 1])/np.diff(samples[:, 0]) if samples.ndim == 2 and len(samples) > 1 else np.zeros(1)
    if len(set(links)) != 2 or len(axis) != 3 or not any(axis) or not (np.all(slopes < 0) or np.all(slopes > 0)):
        raise ValueError('gazebo_grip_pads needs two links, a closing axis and a monotonic grip_aperture')
    return dict(grip_pads=links, grip_axis=axis, grip_closing=1 if slopes[0] < 0 else -1,
                grip_force=float(articulation['joints'][driver]['effort'])/float(np.abs(slopes).max()))


def limit_efforts(urdf_text, groups):
    """URDF text whose joints get at most their group's ``effort``; unchanged without one."""
    limits = {name: group['effort'] for driver, group in (groups or {}).items() if group.get('effort')
              for name in (driver, *group['followers'])}
    if not limits:
        return urdf_text
    root = ET.fromstring(urdf_text)
    for joint in root.findall('joint'):
        limit = joint.find('limit')
        if joint.get('name') in limits and limit is not None:
            limit.set('effort', '%.10g' % min(float(limit.get('effort', 'inf')), limits[joint.get('name')]))
    return ET.tostring(root, encoding='unicode')


def add_display_plugins(urdf_text, hold=False, model_name='', groups=None, coupled_library=''):
    """URDF text with the systems a display run needs; see the module doc.

    Returns *urdf_text* unchanged for robots that already carry
    ``<ros2_control>``: their controllers publish joint states and own the
    joints.
    """
    if has_ros2_control(urdf_text):
        return urdf_text
    blocks = [JOINT_STATE_PUBLISHER]
    if hold:
        # Joint servos alone cannot balance a free humanoid torso. This is
        # a passive preview: disable gravity while retaining measured joint
        # state and the simulator's pose. Physical runs use hold=False.
        for link in ET.fromstring(urdf_text).findall('link'):
            block = ET.Element('gazebo', reference=link.get('name'))
            ET.SubElement(block, 'gravity').text = 'false'
            blocks.append(ET.tostring(block, encoding='unicode'))
        groups = groups or {}
        if groups and not (model_name and coupled_library):
            raise ValueError('Coupled joints need the model name and the CoupledJoints library')
        urdf_text = limit_efforts(urdf_text, groups)
        for driver, group in groups.items():
            plugin = ET.Element('plugin', filename=coupled_library, name='robot_lab::CoupledJoints')
            ET.SubElement(plugin, 'joint_name').text = driver
            ET.SubElement(plugin, 'topic').text = hold_command_topic(model_name, driver)
            ET.SubElement(plugin, 'p_gain').text = '%g' % HOLD_GAIN
            ET.SubElement(plugin, 'max_speed').text = '%g' % group['max_speed']
            if group['followers']:
                ET.SubElement(plugin, 'stop_margin').text = '%g' % COUPLED_STOP_MARGIN
            if group.get('initial') is not None:
                ET.SubElement(plugin, 'initial_position').text = '%.10g' % group['initial']
            if group.get('grip_torsion'):
                ET.SubElement(plugin, 'grip_torsion').text = '%g' % group['grip_torsion']
            if group.get('grip_closing'):
                ET.SubElement(plugin, 'grip_closing').text = '%g' % group['grip_closing']
            for link in group.get('grip_pads') or ():
                ET.SubElement(plugin, 'grip_pad').text = link
            if group.get('grip_pads'):
                ET.SubElement(plugin, 'grip_axis').text = '%.10g %.10g %.10g' % tuple(group['grip_axis'])
                ET.SubElement(plugin, 'grip_force').text = '%.6g' % group['grip_force']
            for follower, (multiplier, offset) in group['followers'].items():
                entry = ET.SubElement(plugin, 'follower')
                for key, value in (('joint_name', follower), ('multiplier', '%.10g' % multiplier),
                                   ('offset', '%.10g' % offset)):
                    ET.SubElement(entry, key).text = value
            blocks.append('<gazebo>%s</gazebo>' % ET.tostring(plugin, encoding='unicode'))
        coupled = {name for driver, group in groups.items() for name in (driver, *group['followers'])}
        for name in holdable_joints(urdf_text, include_mimic=bool(model_name)):
            if name in coupled:
                continue
            topic = ('<topic>%s</topic>' % hold_command_topic(model_name, name)
                     if model_name else '')
            blocks.append(
                '<gazebo><plugin filename="ignition-gazebo-joint-position-'
                'controller-system" name="ignition::gazebo::systems::'
                'JointPositionController"><joint_name>%s</joint_name>%s'
                '<use_velocity_commands>true</use_velocity_commands>'
                '<p_gain>%g</p_gain><cmd_max>%g</cmd_max><cmd_min>%g</cmd_min>'
                '</plugin></gazebo>' % (name, topic, HOLD_GAIN, HOLD_MAX_SPEED,
                                        -HOLD_MAX_SPEED))
    end = urdf_text.rfind("</robot>")
    if end < 0:
        return urdf_text
    return urdf_text[:end] + "\n".join(blocks) + "\n" + urdf_text[end:]
