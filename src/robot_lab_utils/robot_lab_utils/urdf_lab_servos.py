"""Declared lab position servos for URDF arms that ship no control interface.

The same rule as the TIAGo and URDF Panda adapters: every revolute or
prismatic joint with finite source limits (and a continuous joint whose
source declares a range) becomes a bounded position channel
of the shared URDF articulation contract (``urdf_articulation``), with
kp = 40 x effort, kd = 8 x sqrt(effort) and the source velocity capped at
0.35 rad/s (0.05 m/s for prismatic joints). Source mimic joints become
couplings. These are lab simulation servos, not vendor tuning.
"""
import math
import xml.etree.ElementTree as ET

ANGULAR_CAP = .35       # rad/s
LINEAR_CAP = .05        # m/s


# No real joint actuator exceeds this (N m or N); larger source values are placeholders.
MAX_SOURCE_EFFORT = 1e4


def has_source_range(joint):
    """True when the joint's own ``<limit>`` declares a finite lower < upper.

    A revolute or prismatic joint always reads its range from there. A
    continuous joint has none unless its source writes one: Kinova's
    j2s6s200 declares +-2 pi on its continuous joints, Fetch declares none.
    """
    limit = joint.find('limit')
    if limit is None:
        return False
    if joint.get('type') == 'continuous' and (limit.get('lower') is None or limit.get('upper') is None):
        return False
    try:
        low, high = float(limit.get('lower', 0)), float(limit.get('upper', 0))
    except ValueError:
        return False
    return math.isfinite(low) and math.isfinite(high) and low < high


def rate_channel(joint):
    """Velocity channel of a continuous joint without a source range.

    kd = 40 x effort: the full source effort at 0.025 rad/s of speed error,
    so that a load below it turns a held joint only slowly.
    """
    name, limit = joint.get('name'), joint.find('limit')
    if joint.get('type') != 'continuous' or has_source_range(joint):
        raise ValueError('Joint %s has a range; it needs a position channel' % name)
    effort = float(limit.get('effort', 0)) if limit is not None else 0.
    rate = float(limit.get('velocity', 0)) if limit is not None else 0.
    if not (0 < effort <= MAX_SOURCE_EFFORT and 0 < rate < math.inf):
        raise ValueError('Joint %s lacks a usable source effort/velocity' % name)
    return dict(mode='velocity', effort=effort, max_velocity=min(rate, ANGULAR_CAP), kp=0.,
                kd=round(40. * effort, 6))


def lab_servo_articulation(urdf_text, home=None, lab_effort=None, rate_joints=(), idle_joints=()):
    """robot_lab.urdf_articulation.v1 config for every limited movable joint; raises if any is unlimited.

    *lab_effort* names joints whose source effort is a placeholder and the
    lower effort the lab declares for them instead (R2's waist: 1e7 N m in the
    source). It never raises a source limit and has to be used up.

    *rate_joints* names continuous joints without a source range (PR2's
    forearm and wrist rolls): they become velocity channels, which hold by
    commanding zero speed. *idle_joints* get no servo and turn freely (PR2's
    caster wheels). Both lists have to be used up as well.
    """
    root = ET.fromstring(urdf_text)
    lab_effort = dict(lab_effort or {})
    rate_joints, idle_joints = set(rate_joints), set(idle_joints)
    joints, couplings = {}, {}
    for joint in root.findall('joint'):
        kind = joint.get('type')
        if kind not in ('revolute', 'prismatic', 'continuous'):
            continue
        name = joint.get('name')
        limit = joint.find('limit')
        if name in idle_joints:
            idle_joints.remove(name)
            continue
        if name in rate_joints:
            rate_joints.remove(name)
            joints[name] = rate_channel(joint)
            continue
        if limit is None or not has_source_range(joint):
            raise ValueError('Joint %s has no finite source position limits' % name)
        low, high = float(limit.get('lower', 0)), float(limit.get('upper', 0))
        effort, rate = float(limit.get('effort', 0)), float(limit.get('velocity', 0))
        if not (low < high and effort > 0 and rate > 0 and all(map(math.isfinite, (low, high, effort, rate)))):
            raise ValueError('Joint %s lacks positive source effort/velocity or a range' % name)
        if name in lab_effort:
            declared = float(lab_effort.pop(name))
            if not 0 < declared <= min(effort, MAX_SOURCE_EFFORT):
                raise ValueError('Joint %s lab effort %g is not below its source effort %g' % (name, declared, effort))
            effort = declared
        if effort > MAX_SOURCE_EFFORT:
            # R2's hand joints declare 1e7 and +-4 rad: placeholders, not
            # actuator limits; servos built from them freeze the joint.
            raise ValueError('Joint %s effort %g is a placeholder, not a source limit' % (name, effort))
        mimic = joint.find('mimic')
        if mimic is not None:
            couplings[name] = dict(joint=mimic.get('joint'), multiplier=float(mimic.get('multiplier', 1)),
                                   offset=float(mimic.get('offset', 0)))
            continue
        cap = LINEAR_CAP if kind == 'prismatic' else ANGULAR_CAP
        joints[name] = dict(mode='position', lower=low, upper=high, effort=effort,
                            max_velocity=min(rate, cap), kp=round(40. * effort, 6),
                            kd=round(8. * math.sqrt(effort), 6))
    if lab_effort:
        raise ValueError('No such joints for a lab effort: %s' % ', '.join(sorted(lab_effort)))
    if rate_joints or idle_joints:
        raise ValueError('No such movable joints: %s' % ', '.join(sorted(rate_joints | idle_joints)))
    if not joints:
        raise ValueError('No limited movable joints')
    home = dict(home or {})
    rest = {n: min(max(float(home.get(n, 0.)), j['lower']), j['upper']) for n, j in joints.items()
            if j['mode'] == 'position'}
    return dict(schema='robot_lab.urdf_articulation.v1', panel='arm', home=rest, joints=joints,
                couplings=couplings)
