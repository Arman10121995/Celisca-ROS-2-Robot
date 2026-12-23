"""Arm transport plan for a bench hand carried by a URDF arm (ROADMAP R5.8, 2026-12-21).

The hand (robot_lab_utils.hand_arm) hangs level under the arm's adapter plate in its bench orientation, so the
grasp designed on the bench keeps its pose relative to the object when the arm puts the adapter where the bench
lift held the hand. This module plans the arm only; the hand's declared grasp stages close and open it. MuJoCo is
used here only as the private kinematics and collision model of arm_pick_place.ArmScene; nothing here commands or
reads a plant.

Stages (adapter positions, adapter frame kept level):
  above_object   joint move from the current arm pose to the approach height over the grasp (else: level the
                 adapter in place, then straight across)
  down_to_grasp  straight down to the grasp, hand open
  (close)        the hand's grasp stages, run by the executor
  lift           straight up by the lift height, object held (and held still, judged)
  clear          on straight up to the carry height: fingers wrapped below the object hang beside its post
  carry          straight across at that height to over the place support
  lower          straight down to the place, object held
  (open)         the hand's release, run by the executor
  raise          straight up to the approach height, hand open
  return_home    joint move back to the arm's home (else: straight up to home's adapter height first, else also
                 straight across to over home's adapter position)

With a declared side exit (a horizontal hand motion) the closed hand leaves and enters its supports sideways: the
lift rises SIDE_RISE_M, slides by the exit and rises on; the carry ends over the place plus the exit, and the lower
descends there to SIDE_RISE_M, slides back and sets down. A hand whose closed fingertips hang below the object, inside
its footprint (the LEAP, 82 mm), cannot pass a plate under the object vertically (2026-12-23).

The lift is planned from the measured finger angles once the hand has closed, the transfer from the measured hand
and object once the lifted object has been held, and the departure from the measured object once the hand has
opened. Collision rules are ArmScene's, with three differences for a dexterous hand: of the contacts between two robot
geoms only the hand against the arm counts (the closed grasp folds fingers against each other and the palm); the
fingers may touch the object only while they hold it and on the straight raise off it; and the hand may touch the
support under the object during the lift, the clear and the raise (the fingers wrap below the object's edges,
against its post, as on the bench), never during the lower.
"""
from __future__ import annotations

import math
from typing import Dict, Sequence

import numpy as np

from .arm_pick_place import CART_STEP_M, JOINT_STEP_RAD, ArmScene, ArmSpec, Box, PlanningError, _seeds

LEVEL = np.eye(3)
STAGES = ('above_object', 'down_to_grasp', 'lift', 'clear', 'carry', 'lower', 'raise', 'return_home')


def arm_spec(contract, arm_joints, hand_joints, tool_body, tcp_offset, tcp_quat):
    """ArmScene description of the arm and hand: the adapter frame is the TCP, every hand joint a finger."""
    missing = [n for n in (*arm_joints, *hand_joints) if n not in contract['joints']]
    if missing:
        raise ValueError('contract lacks joints: %s' % missing)
    couplings = {follower: (c['joint'], c['multiplier']) for follower, c in contract.get('couplings', {}).items()}
    return ArmSpec(arm_joints=list(arm_joints), finger_joints=list(hand_joints), tool_body=tool_body,
                   tcp_offset=tuple(tcp_offset), tcp_quat=tuple(tcp_quat), tool_yaw_offset=0., couplings=couplings)


def tool_frame(urdf_text, bodies, link):
    """(body, tcp_offset, tcp_quat wxyz) of a URDF link in the MuJoCo import, which merges fixed links into their
    nearest moving ancestor: the link's pose in the first ancestor that is one of ``bodies``, through fixed joints."""
    import xml.etree.ElementTree as ET
    from scipy.spatial.transform import Rotation
    joints = {j.find('child').get('link'): j for j in ET.fromstring(urdf_text).findall('joint')}
    position, rotation = np.zeros(3), Rotation.identity()
    while link not in bodies:
        joint = joints.get(link)
        if joint is None or joint.get('type') != 'fixed':
            raise ValueError('%s is not fixed to a body of the import' % link)
        origin = joint.find('origin')
        xyz = np.array([float(v) for v in (origin.get('xyz', '0 0 0') if origin is not None else '0 0 0').split()])
        rpy = [float(v) for v in (origin.get('rpy', '0 0 0') if origin is not None else '0 0 0').split()]
        parent = Rotation.from_euler('xyz', rpy)
        position, rotation = xyz + parent.apply(position), parent * rotation
        link = joint.find('parent').get('link')
    x, y, z, w = rotation.as_quat()
    return link, tuple(map(float, position)), (float(w), float(x), float(y), float(z))


def _arm_hand_names(scene):
    """(arm geom names, hand geom names) as ArmScene.collisions reports them: the arm is the bodies of the planned
    arm joints below the tool body, the hand every finger body and the tool body (the palm merges into it)."""
    cached = getattr(scene, '_arm_hand_names', None)
    if cached is None:
        m, mj = scene.model, scene.mj
        tool = mj.mj_name2id(m, mj.mjtObj.mjOBJ_BODY, scene.spec.tool_body)
        arm_bodies = {int(m.jnt_bodyid[mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT, n)]) for n in scene.spec.arm_joints} - {tool}

        def name(g):
            return mj.mj_id2name(m, mj.mjtObj.mjOBJ_GEOM, g) or str(g)
        arm = {name(g) for g in scene.robot_geoms if int(m.geom_bodyid[g]) in arm_bodies}
        hand = {name(g) for g in scene.robot_geoms if g in scene.finger_geoms or int(m.geom_bodyid[g]) == tool}
        cached = scene._arm_hand_names = (arm, hand)
    return cached


def _hits(scene, touching=(), holding=False, **allow):
    """ArmScene collisions that involve the scenery or the object, or the hand against the arm; not two hand geoms,
    nor the hand against a ``touching`` support, nor (``holding``) the fingers against the object."""
    allowed = {'obstacle_' + name for name in touching}
    arm, hand = _arm_hand_names(scene)
    found = []
    for hit in scene.collisions(allow_fingers=holding, **allow):
        pair = {hit[0], hit[1]}
        scenery = hit[0].startswith(('obstacle_', 'object')) or hit[1].startswith(('obstacle_', 'object'))
        if scenery and not (pair & allowed and 'object' not in pair):
            found.append(hit)
        elif not scenery and pair & arm and pair & hand:
            found.append(hit)
    return found


def _line(scene, start, end_position, fingers, **allow):
    """IK waypoints along the straight adapter line, adapter level, every configuration checked."""
    scene.set_joints(dict(start, **fingers))
    begin = scene.tcp()[0]
    length = float(np.linalg.norm(np.asarray(end_position) - begin))
    steps = max(1, int(math.ceil(length / CART_STEP_M)))
    q, path = dict(start), []
    for k in range(1, steps + 1):
        point = begin + (np.asarray(end_position) - begin) * k / steps
        solution = scene.solve(point, LEVEL, q, fingers)
        if solution is None:
            raise PlanningError('no IK %.0f%% along a straight move' % (100 * k / steps))
        jump = max(abs(solution[n] - q[n]) for n in q)
        if jump > .25:
            raise PlanningError('IK jumped %.2f rad along a straight move' % jump)
        scene.set_joints(dict(solution, **fingers))
        hits = _hits(scene, **allow)
        if hits:
            raise PlanningError('collision along a straight move: %s' % hits[:3])
        q = solution
        path.append(dict(solution))
    return path


def _lines(scene, start, points, fingers, **allow):
    """Consecutive straight adapter lines through ``points``."""
    path = []
    for point in points:
        path += _line(scene, path[-1] if path else start, point, fingers, **allow)
    return path


def _segment(scene, start, end, fingers, **allow):
    """Collision-checked linear joint interpolation; returns [end]."""
    names = scene.spec.arm_joints
    a, b = np.array([start[n] for n in names]), np.array([end[n] for n in names])
    steps = max(1, int(math.ceil(np.abs(b - a).max() / JOINT_STEP_RAD)))
    for k in range(1, steps + 1):
        scene.set_joints(dict(zip(names, a + (b - a) * k / steps), **fingers))
        hits = _hits(scene, **allow)
        if hits:
            raise PlanningError('collision on a joint move: %s' % hits[:3])
    return [dict(end)]


def plan_approach(scene: ArmScene, current: Dict[str, float], home: Dict[str, float], open_fingers: Dict[str, float],
                  pick: Sequence[float], *, approach=.10, seeds=()):
    """{above_object, down_to_grasp}: from the current arm pose to the adapter grasp position ``pick``, hand open.
    The object must be at its measured pose in the scene."""
    pick = np.asarray(pick, dtype=float)
    arm = {n: current[n] for n in scene.spec.arm_joints}
    above = scene.solve_seeded(pick + [0., 0., approach], LEVEL, _seeds(arm, [home, *seeds]), open_fingers)
    if above is None:
        raise PlanningError('no IK above the grasp')
    plan = dict(above_object=_route(scene, arm, above, open_fingers))
    # The descent ends with the palm just over the object (the bench grasp's 2 mm for the Allegro): penetration, not
    # the routes' OBJECT_CLEARANCE_M, as ArmScene's drop into a pre-grasp.
    plan['down_to_grasp'] = _line(scene, above, pick, open_fingers, object_clearance=False)
    return plan


def _route(scene, start, end, fingers):
    """A direct joint move, else: level the adapter where it is, then a straight line to the end's adapter position
    (a joint move from a turned start can sweep the hanging hand down through the scenery)."""
    try:
        return _segment(scene, start, end, fingers)
    except PlanningError as direct:
        scene.set_joints(dict(end, **fingers))
        goal = scene.tcp()[0]
        scene.set_joints(dict(start, **fingers))
        level = scene.solve(scene.tcp()[0], LEVEL, start, fingers)
        if level is None:
            raise PlanningError('%s; no level adapter at the start' % direct) from None
        try:
            return _segment(scene, start, level, fingers) + _line(scene, level, goal, fingers)
        except PlanningError as error:
            raise PlanningError('%s; via a level start: %s' % (direct, error)) from None


PLACE_CLEARANCE_M = .003     # the hand keeps this from the place support all the way down (not ArmScene's -2 mm)
PLACE_SEARCH_STEP_M = .002
PLACE_SEARCH_M = .010
SUPPORT_INSET_M = .005       # the set-down keeps the object's centre this far inside the support's top edges


SIDE_RISE_M = .006           # a side exit slides the object this far above its support


def _parts(support):
    """A support's obstacle names: one name, or a sequence (a slotted support of several boxes)."""
    return (support,) if isinstance(support, str) else tuple(support)


def support_fingers(scene, grasp: Dict[str, float], fingers: Dict[str, float], support, distance=.003):
    """The hand joints whose links (the joint's body and every body below it) are within ``distance`` of the
    support at the grasp with the measured finger angles: fingers stopped by the post beside the object, not by it."""
    m, mj = scene.model, scene.mj
    scene.set_joints(dict(grasp, **fingers))
    geoms = [scene.obstacle_geoms[name] for name in _parts(support)]
    near = {g for g in scene.finger_geoms
            if min(mj.mj_geomDistance(m, scene.data, g, geom, distance, None) for geom in geoms) < distance}
    found = set()
    for name in scene.spec.finger_joints:
        root = int(m.jnt_bodyid[mj.mj_name2id(m, mj.mjtObj.mjOBJ_JOINT, name)])
        for g in near:
            body = int(m.geom_bodyid[g])
            while body > 0 and body != root:
                body = int(m.body_parentid[body])
            if body == root:
                found.add(name)
                break
    return found


def _support_gap(scene, path, fingers, support):
    """Smallest distance between the hand and a support along a path of arm poses."""
    m, mj = scene.model, scene.mj
    geoms = [scene.obstacle_geoms[name] for name in _parts(support)]
    _arm, hand_names = _arm_hand_names(scene)
    hand = [g for g in scene.robot_geoms if (mj.mj_id2name(m, mj.mjtObj.mjOBJ_GEOM, g) or str(g)) in hand_names]
    gap = math.inf
    for q in path:
        scene.set_joints(dict(q, **fingers))
        gap = min(gap, min(mj.mj_geomDistance(m, scene.data, g, geom, .05, None) for g in hand for geom in geoms))
    return gap


def plan_lift(scene: ArmScene, grasp: Dict[str, float], held_fingers: Dict[str, float], pick_support, *,
              lift=.05, side_exit=None):
    """{lift}: straight up by ``lift`` from the closed grasp with the measured finger angles, the object at its measured
    pose in the scene, which the hand then holds. The hand may drag along the pick support. With ``side_exit`` =
    (dx, dy) it goes up SIDE_RISE_M, sideways, then on up."""
    scene.set_joints(dict(grasp, **held_fingers))
    scene.attach()
    begin = scene.tcp()[0]
    points = [begin + [0., 0., lift]]
    if side_exit is not None:
        points = [begin + [0., 0., SIDE_RISE_M], begin + [*side_exit, SIDE_RISE_M], begin + [*side_exit, lift]]
    return dict(lift=_lines(scene, grasp, points, held_fingers, allow_supports=_parts(pick_support),
                            touching=_parts(pick_support), holding=True))


def plan_transfer(scene: ArmScene, lifted: Dict[str, float], carry_fingers: Dict[str, float], place: Sequence[float],
                  pick_support, place_support, *, carry_height=.12, search=PLACE_SEARCH_M, place_contact=False,
                  side_exit=None):
    """{clear, carry, lower} and the chosen ``place_offset``: from the held lift, the object held where it is in the
    scene, to the adapter place position ``place``: on up to ``carry_height`` above it (fingers that wrap below the
    object hang beside its post), across, and down. Leaves the object attached at the place pose.

    The lower may not touch the place support with the hand: it is checked with ``carry_fingers`` (the targets held
    through the carry, which an unobstructed finger reaches) to keep PLACE_CLEARANCE_M from it, and the set-down
    moves up to ``search`` across the support, in PLACE_SEARCH_STEP_M steps, nearest first, to a point where it is
    clear and the object's centre stays SUPPORT_INSET_M inside the support's top (a post may be narrower than the
    object; a slotted support's top is the bounding box of its parts). With ``place_contact`` the hand may touch the
    place support on the way down, as the bench lowered its grasp back onto its post. A grasp that wraps below the
    object and was stopped by the pick support's side would otherwise land on the place support's edge (2026-12-21).
    With ``side_exit`` the carry ends over the place plus the exit and the lower slides in from there."""
    place = np.asarray(place, dtype=float)
    scene.set_joints(dict(lifted, **carry_fingers))
    begin = scene.tcp()[0]
    height = place[2] + carry_height
    plan = dict(clear=_line(scene, lifted, [begin[0], begin[1], max(height, begin[2])], carry_fingers,
                            touching=_parts(pick_support), holding=True))
    # The support's top: the bounding box of its parts in the first part's frame (a slotted support's rails).
    parts = [scene.obstacles[name] for name in _parts(place_support)]
    frame = parts[0].rotation()
    signs = [np.array(index) * 2 - 1 for index in np.ndindex(2, 2, 2)]
    corners = np.array([frame.T @ (np.asarray(part.position) + part.rotation() @ (sign * np.asarray(part.size) / 2))
                        for part in parts for sign in signs])
    low, high = corners.min(axis=0), corners.max(axis=0)
    steps = int(round(search / PLACE_SEARCH_STEP_M))
    offsets = sorted(((dx * PLACE_SEARCH_STEP_M, dy * PLACE_SEARCH_STEP_M) for dx in range(-steps, steps + 1)
                      for dy in range(-steps, steps + 1)), key=lambda o: (math.hypot(*o), o))
    failures = []
    for dx, dy in offsets:
        if math.hypot(dx, dy) > search + 1e-9:
            continue
        target = place + [dx, dy, 0.]
        entry, points = target, [target]
        if side_exit is not None:
            entry = target + [*side_exit, 0.]
            points = [entry + [0., 0., SIDE_RISE_M], target + [0., 0., SIDE_RISE_M], target]
        try:
            carry = _line(scene, plan['clear'][-1], [entry[0], entry[1], max(height, begin[2])], carry_fingers,
                          holding=True)
            lower = _lines(scene, carry[-1], points, carry_fingers, allow_supports=_parts(place_support), holding=True,
                           touching=_parts(place_support) if place_contact else ())
        except PlanningError as error:
            failures.append(str(error))
            continue
        gap = math.inf if place_contact else _support_gap(scene, lower, carry_fingers, place_support)
        if gap < PLACE_CLEARANCE_M:
            failures.append('hand %.4f m from the support at offset (%.3f, %.3f)' % (gap, dx, dy))
            continue
        scene.set_joints(dict(lower[-1], **carry_fingers))
        position, rotation = scene.tcp()
        centre = frame.T @ (position + rotation @ scene.attached[0])
        if np.any(centre[:2] < low[:2] + SUPPORT_INSET_M) or np.any(centre[:2] > high[:2] - SUPPORT_INSET_M):
            failures.append('object centre not over the support at offset (%.3f, %.3f)' % (dx, dy))
            continue
        plan.update(carry=carry, lower=lower, place_offset=(dx, dy))
        return plan
    raise PlanningError('no clear set-down within %.3f m: %s' % (search, failures[0] if failures else 'none tried'))


def regrasp(scene: ArmScene, arm: Dict[str, float], fingers: Dict[str, float], position, quaternion):
    """Re-attach the object at its measured pose to the hand at its measured arm and finger angles."""
    scene.detach()
    scene.set_joints(dict(arm, **fingers))
    scene.move_object(position, quaternion)
    scene.attach()


def plan_departure(scene: ArmScene, placed: Dict[str, float], home: Dict[str, float], open_fingers: Dict[str, float],
                   place_support, *, approach=.10):
    """{raise, return_home}: from the place pose with the hand opened, straight up, then back to the arm's home.
    The object is released at its measured pose in the scene."""
    scene.detach()
    scene.set_joints(dict(placed, **open_fingers))
    begin = scene.tcp()[0]
    plan = {'raise': _line(scene, placed, begin + [0., 0., approach], open_fingers, object_clearance=False,
                           touching=_parts(place_support), holding=True)}
    plan['return_home'] = _home(scene, plan['raise'][-1], {n: home[n] for n in scene.spec.arm_joints}, open_fingers)
    return plan


def _home(scene, start, home, fingers):
    """Back to the arm's home: a direct joint move; else straight up to home's adapter height, then the joint move;
    else straight up, straight across to over home's adapter position (adapter level), then the joint move. A joint
    move from a turned arm can tilt the hanging hand through the object just released."""
    scene.set_joints(dict(home, **fingers))
    goal = scene.tcp()[0]
    scene.set_joints(dict(start, **fingers))
    point = scene.tcp()[0]
    errors = []
    routes = (lambda: _segment(scene, start, home, fingers),
              lambda: _then(_line(scene, start, [point[0], point[1], max(goal[2], point[2])], fingers), scene, home, fingers),
              lambda: _then(_across(scene, start, point, goal, fingers), scene, home, fingers))
    for route in routes:
        try:
            return route()
        except PlanningError as error:
            errors.append(str(error))
    raise PlanningError('no route home: %s' % '; '.join(errors))


def _then(path, scene, home, fingers):
    return path + _segment(scene, path[-1], home, fingers)


def _across(scene, start, point, goal, fingers):
    height = max(goal[2], point[2])
    up = _line(scene, start, [point[0], point[1], height], fingers)
    return up + _line(scene, up[-1], [goal[0], goal[1], height], fingers)


def support_box(name, centre, size):
    """A static support (a post) for the planning scene."""
    return Box(name, list(centre), [1., 0., 0., 0.], list(size))
