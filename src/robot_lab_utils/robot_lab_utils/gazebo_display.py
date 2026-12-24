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

Pure Python; the plugin blocks are inserted as text so the rest of the
description is passed through byte for byte.
"""
import re
import xml.etree.ElementTree as ET

JOINT_STATE_PUBLISHER = (
    '<gazebo><plugin filename="ignition-gazebo-joint-state-publisher-system" '
    'name="ignition::gazebo::systems::JointStatePublisher"/></gazebo>')

# Velocity servo gain (1/s) of the display hold: the joint velocity command
# is gain * (target - angle), applied within the joint's effort limit.
HOLD_GAIN = 20.0
HOLD_MAX_SPEED = 5.0  # rad/s
COUPLED_SPEED_FACTOR = 2.0  # coupled servo speed limit over the contract's rate limit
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

    ``gazebo_smooth_servo`` adds the other position joints as groups of one.
    Fortress's JointPositionController ignores its gains with
    ``use_velocity_commands`` and closes the whole error in one step, so
    references at 50 Hz kick the arm 50 times a second and shake a held part.

    ``gazebo_grip_torsion`` (m) gives a pair of coupled fingers the torsional
    friction DART's contacts lack; see ``systems/grip_torsion.hh``.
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
    if articulation.get('gazebo_grip_torsion') is not None:
        torsion = float(articulation['gazebo_grip_torsion'])
        if not 0. < torsion < .1 or [len(group['followers']) for group in groups.values()] != [1]:
            raise ValueError('gazebo_grip_torsion needs a coefficient in metres and one pair of coupled fingers')
        next(iter(groups.values()))['grip_torsion'] = torsion
    if articulation.get('gazebo_smooth_servo'):
        driven = {name for driver, group in groups.items() for name in (driver, *group['followers'])}
        for name, spec in articulation['joints'].items():
            if name not in driven and spec['mode'] == 'position':
                groups[name] = dict(max_speed=COUPLED_SPEED_FACTOR * float(spec['max_velocity']), followers={})
    return groups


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
        for driver, group in groups.items():
            plugin = ET.Element('plugin', filename=coupled_library, name='robot_lab::CoupledJoints')
            ET.SubElement(plugin, 'joint_name').text = driver
            ET.SubElement(plugin, 'topic').text = hold_command_topic(model_name, driver)
            ET.SubElement(plugin, 'p_gain').text = '%g' % HOLD_GAIN
            ET.SubElement(plugin, 'max_speed').text = '%g' % group['max_speed']
            if group['followers']:
                ET.SubElement(plugin, 'stop_margin').text = '%g' % COUPLED_STOP_MARGIN
            if group.get('grip_torsion'):
                ET.SubElement(plugin, 'grip_torsion').text = '%g' % group['grip_torsion']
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
