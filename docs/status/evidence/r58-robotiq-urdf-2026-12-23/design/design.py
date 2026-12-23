"""Offline Robotiq 2F-85 bench grasp: PyBullet with the lab's URDFArticulation, the spawner's motor rule and gears.
The LEAP harness (r58-leap-arm-transport-2026-12-23/design/design.py) for one motor and mechanical followers; the post and
block stand where worlds/robotiq_bench.world puts them.
usage: design.py <robotiq_description directory> ['<kwargs json>' ...]"""
import json, math, os, sys
from pathlib import Path
ROOT = '/workspace/molar/ros_ws/bumperbot_ws/src/'
sys.path[:0] = [ROOT+'robot_lab_utils', ROOT+'robot_lab_pybullet/python']
import pybullet as p
from robot_lab_pybullet.pybullet_spawner import _cap_joint_damping
from robot_lab_utils import robotiq_bench as bench
from robot_lab_utils.urdf_articulation import URDFArticulation
from robot_lab_utils.urdf_inertia import bullet_frame_inertials
HERE = Path(__file__).resolve().parent
TRACE = os.environ.get('TRACE')


def run(folder, stages=None, seconds=None, effort=None, mass=.1, shift=(0., 0., 0.), mu=1., dt=1/240., self_collision=False,
        knuckle_release=0., erp=bench.GEAR_ERP, passive=False, iterations=50):
    desc = bullet_frame_inertials(bench.bench_description((folder/'urdf/robotiq_2f_85_macro.urdf.xacro').read_text(), folder))
    path = HERE/('model_%d.urdf' % os.getpid()); path.write_text(desc)
    cfg = bench.articulation(desc)
    if effort:
        from robot_lab_utils.hand_bench import servo
        cfg['joints'][bench.KNUCKLE].update(servo(effort, .5))
    p.resetSimulation(); p.setGravity(0, 0, -9.81); p.setTimeStep(dt); p.setPhysicsEngineParameter(numSolverIterations=iterations)
    flags = p.URDF_USE_INERTIA_FROM_FILE | (p.URDF_USE_SELF_COLLISION | p.URDF_USE_SELF_COLLISION_EXCLUDE_PARENT if self_collision else 0)
    r = p.loadURDF(str(path), useFixedBase=True, flags=flags); _cap_joint_damping(r, dt)
    idx = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r))}
    names = {i: p.getJointInfo(r, i)[12].decode() for i in range(p.getNumJoints(r))}
    p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=[2, 2, .05]), basePosition=[0, 0, -.05])
    x, y, z = (a+b for a, b in zip(bench.BENCH_BLOCK, shift)); top = z-.02
    post = p.createMultiBody(0, p.createCollisionShape(p.GEOM_BOX, halfExtents=[.006, .006, top/2]), basePosition=[.032, 0, top/2])
    c = p.createMultiBody(mass, p.createCollisionShape(p.GEOM_BOX, halfExtents=[.02]*3), basePosition=[x, y, z])
    p.changeDynamics(c, -1, localInertiaDiagonal=[mass*.04**2/6]*3)
    for b in (post, c): p.changeDynamics(b, -1, lateralFriction=mu, frictionAnchor=True)
    for i in range(p.getNumJoints(r)): p.changeDynamics(r, i, lateralFriction=1.)
    for coupling in cfg['couplings'].values(): coupling.update(passive=True) if passive else None
    a = URDFArticulation(cfg, desc, path)
    for n, v in cfg['home'].items(): p.resetJointState(r, idx[n], v)
    for follower, coupling in a.couplings.items():
        gear = p.createConstraint(r, idx[follower], r, idx[coupling['joint']], p.JOINT_GEAR, [1, 0, 0], [0, 0, 0], [0, 0, 0])
        p.changeConstraint(gear, gearRatio=-1., erp=erp, relativePositionTarget=0., maxForce=a.joints[follower]['effort']*2.5)
    for n in a.grip: p.changeDynamics(r, idx[n], frictionAnchor=True)
    log = dict(err=0.)

    def tick(n):
        for _ in range(n):
            a.heartbeat()
            st = {k: p.getJointState(r, idx[k]) for k in a.joints}
            out = a.step({k: v[0] for k, v in st.items()}, {k: v[1] for k, v in st.items()}, dt)
            for k, tg in out['position'].items():
                if a.couplings.get(k, {}).get('passive'):
                    p.setJointMotorControl2(r, idx[k], p.VELOCITY_CONTROL, force=0.); continue
                s = a.joints[k]; f = s['effort']
                if k in a.grip: f = min(f, max(.05*f, s['kp']*abs(tg-st[k][0])))
                p.setJointMotorControl2(r, idx[k], p.POSITION_CONTROL, targetPosition=tg, force=f, maxVelocity=s['max_velocity'],
                                        positionGain=.1, velocityGain=1.)
            p.stepSimulation()
            log['n'] = log.get('n', 0)+1
            if TRACE and (log['n'] % 60 == 0 or (a.fault and not log.get('f'))):
                log['f'] = bool(a.fault)
                print(round(log['n']*dt, 2), a.fault or '', {k.replace(bench.PREFIX, '').replace('_joint', ''): (round(v[0], 3), round(v[1], 2)) for k, v in st.items()}, 'cmd', {k[-20:]: round(v, 3) for k, v in out['position'].items() if k == bench.KNUCKLE}, 'cube', [round(v, 4) for v in cube()[0]], round(cube()[1], 3))
            log['err'] = max([log['err']]+[abs(st[k][0]-st[bench.KNUCKLE][0]) for k in a.couplings])

    def cmd(targets, s):
        a.heartbeat(); assert a.command(dict(plant_id=a.plant_id, targets=targets)), (a.status, a.fault)
        tick(int(s/dt))

    def cube():
        pos, q = p.getBasePositionAndOrientation(c)
        return pos, math.acos(max(-1., min(1., 1-2*(q[0]**2+q[1]**2))))
    q = lambda: {k.replace(bench.PREFIX, '').replace('_joint', ''): round(p.getJointState(r, idx[k])[0], 4) for k in a.joints}
    tick(120); z0 = cube()[0]
    cmd({bench.LIFT: 0.}, 2.); arrived = cube()[0]
    for stage, s in zip(stages or bench.GRASP_STAGES, seconds or bench.GRASP_SECONDS): cmd(stage, s)
    tick(120); g = cube(); closed = q(); touch = {}
    for cp in p.getContactPoints(r, c): touch[names[cp[3]]] = round(touch.get(names[cp[3]], 0)+cp[9], 2)
    own = sorted({(names[cp[3]], names[cp[4]]) for cp in p.getContactPoints(r, r)})
    cmd({bench.LIFT: .05}, 1.5); zs, tilts = [], []
    for _ in range(30):
        tick(24); pos, tilt = cube(); zs.append(pos[2]-p.getJointState(r, idx[bench.LIFT])[0]); tilts.append(tilt)
    h = cube()[0]; cmd({bench.LIFT: 0.}, 2.); ret = cube()[0]
    cmd({bench.KNUCKLE: knuckle_release}, 3.); cmd({bench.LIFT: .1}, 2.); e, etilt = cube()
    path.unlink()
    res = dict(approach_shift=round(math.dist(arrived, z0), 5), closed=closed, touch=touch, self_contacts=own, grasp_shift=round(math.dist(g[0], z0), 4),
               rise=round(h[2]-z0[2], 4), hold_slip=round(max(zs)-min(zs), 4), hold_tilt=round(max(tilts), 3),
               returned=round(ret[2]-z0[2], 4), release=round(math.dist(e, ret), 4), end_tilt=round(etilt, 3), follower_error=round(log['err'], 4))
    res['failed'] = [n for n, ok in (('grasp', res['grasp_shift'] < .01), ('lift', abs(res['rise']-.05) < .01),
        ('hold', res['hold_slip'] < .01 and res['hold_tilt'] < .15), ('returned', abs(res['returned']) < .005),
        ('release', res['release'] < .005 and etilt < .15)) if not ok]
    return res


if __name__ == '__main__':
    p.connect(p.DIRECT)
    for text in sys.argv[2:] or ['{}']:
        print(text, json.dumps(run(Path(sys.argv[1]).resolve(), **json.loads(text))), flush=True)
