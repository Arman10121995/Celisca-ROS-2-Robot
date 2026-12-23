"""Offline bench-hand grasp design: PyBullet with the lab's URDFArticulation and the spawner's motor rule.

As the Allegro harness (r58-allegro-urdf-2026-12-10/design/design.py), for any hand_bench hand: the post is placed so
the block top sits `gap` under the palm link's lowest collision point at the grasp lift, measured at Home
(fingers and thumb may hang beside the block).
usage: design.py '<pose json>' ['<kwargs json>']   (module leap_bench unless kwargs names another)
"""
import importlib, json, math, sys
from pathlib import Path
sys.path.insert(0, '/workspace/molar/ros_ws/bumperbot_ws/src/robot_lab_utils')
import pybullet as p
from robot_lab_utils.urdf_articulation import URDFArticulation
HANDS = dict(leap_bench=('leap_hand', 'leap_hand_right.urdf'), allegro_bench=('allegro_hand', 'allegro_hand_right.urdf'),
             shadow_bench=('shadow_hand', 'shadow_hand_right.urdf'))
ROOT = Path('/workspace/molar/robot_lab_runtime/external_assets/sources/dex_urdf_vendor/f5e7132f22108164577fea4c25ef99b5cc0e1900/robots/hands')
state = {}


def load(module='leap_bench'):
    if state.get('module') != module:
        bench = importlib.import_module('robot_lab_utils.'+module); folder, urdf = HANDS[module]
        desc = bench.bench_description((ROOT/folder/urdf).read_text(), ROOT/folder)
        if state.get('massless', True):
            from robot_lab_utils.urdf_inertia import bullet_frame_inertials
            desc = bullet_frame_inertials(desc)
        path = Path('/workspace/molar/robot_lab_runtime/r58-allegro-transport-20261223')/('%s_%s_%d.urdf' % (module, state.get('massless', True), __import__('os').getpid())); path.write_text(desc)
        state.update(module=module, bench=bench, desc=desc, path=path, cfg=bench.articulation(desc))
    return state


def run(pose, cube=(.07, 0., .05), mass=.1, grasp_lift=0., mu=1., dt=1/240., gap=.002, mu_hand=None, stages=None,
        module='leap_bench', post=.03, close_s=(5., 4.), palm=None, release=None, self_collision=False, stem=None):
    s = load(module); bench, cfg, desc = s['bench'], s['cfg'], s['desc']; LIFT = bench.LIFT
    p.resetSimulation(); p.setGravity(0, 0, -9.81); p.setTimeStep(dt)
    p.setPhysicsEngineParameter(numSolverIterations=400 if module == 'shadow_bench' else 50)   # the profile's pybullet_solver_iterations
    # self_collision: the hand's links collide with each other (not with their parent), as on Isaac (2026-12-17)
    flags = p.URDF_USE_INERTIA_FROM_FILE | (p.URDF_USE_SELF_COLLISION | p.URDF_USE_SELF_COLLISION_EXCLUDE_PARENT if self_collision else 0)
    r = p.loadURDF(str(s['path']), useFixedBase=True, flags=flags)
    import sys as _s; _s.path.insert(0, '/workspace/molar/ros_ws/bumperbot_ws/src/robot_lab_pybullet/python')
    from robot_lab_pybullet.pybullet_spawner import _cap_joint_damping; _cap_joint_damping(r, dt)   # as the spawner
    p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=[2, 2, .05]), basePosition=[0, 0, -.05])
    idx = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r))}
    for n, v in cfg['home'].items(): p.resetJointState(r, idx[n], v)
    p.resetJointState(r, idx[LIFT], grasp_lift); p.performCollisionDetection()
    palm = palm or dict(leap_bench='palm_lower', allegro_bench='base_link', shadow_bench='palm')[module]
    link = next(i for i in range(p.getNumJoints(r)) if p.getJointInfo(r, i)[12].decode() == palm)
    low = p.getAABB(r, link)[0][2]
    p.resetJointState(r, idx[LIFT], cfg['home'][LIFT])
    cx, cy, size = cube; ctop = low-gap; cz = ctop-size/2; ptop = cz-size/2
    if stem is None:
        ped = p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=[post/2, post/2, ptop/2]), basePosition=[cx, cy, ptop/2])
    else:   # a 5 mm plate of side `post` on a 6 mm stem at offset `stem` (the *_transport fixtures)
        ped = p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=[post/2, post/2, .0025]), basePosition=[cx, cy, ptop-.0025])
        rod = p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=[.003, .003, (ptop-.005)/2]), basePosition=[cx+stem[0], cy+stem[1], (ptop-.005)/2])
    c = p.createMultiBody(mass, p.createCollisionShape(p.GEOM_BOX, halfExtents=[size/2]*3), basePosition=[cx, cy, cz])
    for b in (ped, c): p.changeDynamics(b, -1, lateralFriction=mu, frictionAnchor=True)
    for i in range(p.getNumJoints(r)): p.changeDynamics(r, i, lateralFriction=mu if mu_hand is None else mu_hand)
    a = URDFArticulation(cfg, desc, s['path'])
    t = [0.]

    def tick(n):
        for _ in range(n):
            a.heartbeat()
            st = {k: p.getJointState(r, idx[k]) for k in a.joints}
            out = a.step({k: v[0] for k, v in st.items()}, {k: v[1] for k, v in st.items()}, dt)
            for k, tg in out['position'].items():
                spec = a.joints[k]; f = spec['effort']
                if k in a.grip: f = min(spec['effort'], max(.05*spec['effort'], spec['kp']*abs(tg-st[k][0])))
                p.setJointMotorControl2(r, idx[k], p.POSITION_CONTROL, targetPosition=tg, force=f,
                                        maxVelocity=spec['max_velocity'], positionGain=.1, velocityGain=1.)
            p.stepSimulation(); t[0] += dt

    def cmd(targets, seconds):
        a.heartbeat(); ok = a.command(dict(plant_id=a.plant_id, targets=targets)); assert ok, (a.status, a.fault)
        tick(int(seconds/dt))

    def cube_pose():
        pos, q = p.getBasePositionAndOrientation(c)
        return list(pos), math.acos(max(-1., min(1., 1-2*(q[0]**2+q[1]**2))))
    tick(int(.5/dt)); z0 = cube_pose()[0][2]
    cmd({LIFT: grasp_lift}, 2.)
    for stage, seconds in zip(stages or (pose,), close_s):
        cmd(stage, seconds)
    g, _ = cube_pose(); contacts = len(p.getContactPoints(r, c))
    names = {i: p.getJointInfo(r, i)[12].decode() for i in range(p.getNumJoints(r))}
    touch = {}
    for cp in p.getContactPoints(r, c):
        touch[names[cp[3]]] = round(touch.get(names[cp[3]], 0.)+cp[9], 2)
    closed_joints = {k: round(p.getJointState(r, idx[k])[0], 3) for k in cfg['joints']}
    self_contacts = sorted({(names[cp[3]], names[cp[4]]) for cp in p.getContactPoints(r, r)})
    ped_contacts = sorted({names[cp[3]] for b in ([ped] if stem is None else [ped, rod]) for cp in p.getContactPoints(r, b)})
    cmd({LIFT: grasp_lift+.05}, 1.5)
    tilts = []; zs = []
    for _ in range(30):
        tick(int(.1/dt)); pos, tilt = cube_pose(); tilts.append(tilt); zs.append(pos[2]-p.getJointState(r, idx[LIFT])[0])
    h, _ = cube_pose()
    cmd({LIFT: grasp_lift}, 2.)
    ret, _ = cube_pose()
    for stage in (release or ((tuple(pose), 6.),)):
        group, seconds, hold = (*stage, ())[:3]   # hold: joints commanded to their measured angle in this stage
        cmd(dict({k: cfg['home'][k] for k in group}, **{k: p.getJointState(r, idx[k])[0] for k in hold}), seconds)
    cmd({LIFT: cfg['home'][LIFT]}, 2.)
    e, etilt = cube_pose()
    res = dict(t=round(t[0], 1), palm_low=round(low, 4), grasp_contacts=contacts, touch=touch,
               self_contacts=self_contacts, ped_contacts=ped_contacts, closed_joints=closed_joints,
               grasp_shift=round(math.dist(g, (cx, cy, z0)), 4), rise=round(h[2]-z0, 4),
               hold_slip=round(max(zs)-min(zs), 4), hold_tilt=round(max(tilts), 3), returned=round(ret[2]-z0, 4),
               release=round(math.dist(e, ret), 4), end_tilt=round(etilt, 3))
    res['failed'] = [name for name, good in (('grasp', res['grasp_shift'] < .01), ('lift', abs(res['rise']-.05) < .01),
        ('hold', res['hold_slip'] < .01 and res['hold_tilt'] < .15), ('returned', abs(res['returned']) < .005),
        ('release', res['release'] < .005 and res['end_tilt'] < .15)) if not good]
    res['ok'] = bool(res['grasp_shift'] < .01 and abs(res['rise']-.05) < .01 and res['hold_slip'] < .01 and res['hold_tilt'] < .15
                     and abs(res['returned']) < .005 and res['release'] < .005 and res['end_tilt'] < .15)
    return res


if __name__ == '__main__':
    p.connect(p.DIRECT)
    pose = json.loads(sys.argv[1]); kw = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
    print(json.dumps(run(pose, **kw)))
