"""Offline Allegro bench grasp design: PyBullet with the lab's URDFArticulation and the spawner's motor rule."""
import sys, json, math
sys.path.insert(0,'/workspace/molar/ros_ws/bumperbot_ws/src/robot_lab_utils')
from pathlib import Path
import pybullet as p
from robot_lab_utils.allegro_bench import bench_description, articulation, LIFT
from robot_lab_utils.urdf_articulation import URDFArticulation
SRC=Path('/workspace/molar/robot_lab_runtime/external_assets/sources/dex_urdf_vendor/f5e7132f22108164577fea4c25ef99b5cc0e1900/robots/hands/allegro_hand')
desc=bench_description((SRC/'allegro_hand_right.urdf').read_text(), SRC); Path('bench.urdf').write_text(desc)
cfg=articulation(desc)
def run(pose, cube=(0.13,0.,0.05), mass=.1, grasp_lift=.0, mu=1., log=False, dt=1/240., gap=.004, mu_hand=None, staged=False):
    p.resetSimulation(); p.setGravity(0,0,-9.81); p.setTimeStep(dt)
    r=p.loadURDF('bench.urdf', useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE)
    p.createMultiBody(0,p.createCollisionShape(p.GEOM_BOX,halfExtents=[2,2,.05]),basePosition=[0,0,-.05])
    idx={p.getJointInfo(r,i)[1].decode():i for i in range(p.getNumJoints(r))}
    cx,cy,size=cube; top=.32+grasp_lift+0.0-0.0  # palm bottom ~ 0.308+lift
    # pedestal so the cube top sits 4 mm under the palm at the grasp lift
    palm_bottom=.32+grasp_lift-.0117
    ctop=palm_bottom-gap; cz=ctop-size/2; ptop=cz-size/2
    ped=p.createMultiBody(0,p.createCollisionShape(p.GEOM_BOX,halfExtents=[.015,.015,ptop/2]),basePosition=[cx,cy,ptop/2])
    c=p.createMultiBody(mass,p.createCollisionShape(p.GEOM_BOX,halfExtents=[size/2]*3),basePosition=[cx,cy,cz])
    for b in (ped,c): p.changeDynamics(b,-1,lateralFriction=mu,frictionAnchor=True)
    for i in range(p.getNumJoints(r)): p.changeDynamics(r,i,lateralFriction=mu if mu_hand is None else mu_hand)
    a=URDFArticulation(cfg, desc, Path('bench.urdf'))
    for n,v in cfg['home'].items(): p.resetJointState(r,idx[n],v)
    t=[0.]
    def tick(n):
        for _ in range(n):
            a.heartbeat()
            st={k:p.getJointState(r,idx[k]) for k in a.joints}
            out=a.step({k:v[0] for k,v in st.items()},{k:v[1] for k,v in st.items()},dt)
            for k,tg in out['position'].items():
                spec=a.joints[k]; f=spec['effort']
                if k in a.grip: f=min(spec['effort'],max(.05*spec['effort'],spec['kp']*abs(tg-st[k][0])))
                p.setJointMotorControl2(r,idx[k],p.POSITION_CONTROL,targetPosition=tg,force=f,maxVelocity=spec['max_velocity'],positionGain=.1,velocityGain=1.)
            p.stepSimulation(); t[0]+=dt
    def cmd(targets, seconds):
        a.heartbeat(); ok=a.command(dict(plant_id=a.plant_id, targets=targets)); assert ok, (a.status, a.fault, a.initialized)
        tick(int(seconds/dt))
    def cube_pose(): pos,q=p.getBasePositionAndOrientation(c); return list(pos), p.getEulerFromQuaternion(q)
    tick(int(.5/dt))
    z0=cube_pose()[0][2]
    cmd({LIFT:grasp_lift}, 1.5)
    contact_before=len(p.getContactPoints(r,c))
    if staged:
        thumb={k:v for k,v in pose.items() if k.split('_')[1] in ('12','13','14','15')}
        cmd({k:v for k,v in pose.items() if k not in thumb}, 5.)
        cmd(thumb, 4.)
    else:
        cmd(pose, 6.)
    g=cube_pose(); cont=len(p.getContactPoints(r,c))
    cmd({LIFT:grasp_lift+.05}, 1.)
    cmd({LIFT:grasp_lift+.05}, 3.)
    h=cube_pose(); supp=len(p.getContactPoints(c,ped))
    cmd({LIFT:grasp_lift}, 1.)
    cmd({k:cfg['home'][k] for k in pose}, 6.)
    cmd({LIFT:.10}, 1.5)
    e=cube_pose()
    res=dict(t=round(t[0],1), contacts_before=contact_before, grasp_contacts=cont, grasp_shift=[round(g[0][i]-cx if i==0 else g[0][i]-(cy if i==1 else z0),4) for i in range(3)],
             held_rise=round(h[0][2]-z0,4), held_support_contacts=supp, held_tilt=[round(v,3) for v in h[1]],
             end=[round(e[0][0]-cx,4),round(e[0][1]-cy,4),round(e[0][2]-z0,4)], end_tilt=[round(v,3) for v in e[1]], hand_contacts_end=len(p.getContactPoints(r,c)))
    return res
if __name__=='__main__':
    p.connect(p.DIRECT)
    pose=json.loads(sys.argv[1]); kw=json.loads(sys.argv[2]) if len(sys.argv)>2 else {}
    print(json.dumps(run(pose,**kw)))
