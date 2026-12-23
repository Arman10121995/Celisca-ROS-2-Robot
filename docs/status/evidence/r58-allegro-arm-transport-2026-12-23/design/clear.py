import sys; sys.path.insert(0,__file__.rsplit('/',1)[0])
import pybullet as p, design as d, search as s
from robot_lab_utils import allegro_bench; s.d=d; s.b=allegro_bench; p.connect(p.DIRECT)
for c in ((1.5,0.,.3,1.2,.2,0.,.9,1.,.08),(1.5,0.,0.,1.2,.2,0.,.9,1.,.08)):
    st=s.stages(c); r=s.one((c,(1.,0.,0.)))[1]; print('RES',c,r['ok'],r['palm_low'],r['touch'],r['self_contacts'])
    p.resetSimulation(); b=p.loadURDF(str(d.state['path']),useFixedBase=True)
    n={p.getJointInfo(b,i)[1].decode():i for i in range(p.getNumJoints(b))}; ln={i:p.getJointInfo(b,i)[12].decode() for i in range(p.getNumJoints(b))}
    for k,v in r['closed_joints'].items(): p.resetJointState(b,n[k],v)
    ptop=r['palm_low']-.052
    for w in (.024,.03):
        for name,ex,ey in (('straight',0,0),('+y',0,.1),('-y',0,-.1),('+x+y',.03,.1),('-x',-.1,0)):
            # the hand moving by (ex,ey) sweeps the support the other way
            best={}
            for f in range(21):
                q=p.createMultiBody(0,p.createCollisionShape(p.GEOM_BOX,halfExtents=[w/2,w/2,.0025]),basePosition=[.08-ex*f/20,-ey*f/20,ptop-.0025])
                m=p.createMultiBody(0,p.createCollisionShape(p.GEOM_BOX,halfExtents=[.003,.003,.09]),basePosition=[.08-ex*f/20,-ey*f/20,ptop-.095])
                col=p.createMultiBody(0,p.createCollisionShape(p.GEOM_BOX,halfExtents=[w/2,w/2,.09]),basePosition=[.08,0,ptop-.09]) if name=='straight' and f==0 else None
                for tag,x in (('plate',q),('stem',m),('column',col)):
                    if x is None: continue
                    for cp in p.getClosestPoints(b,x,.05): best[tag]=min(best.get(tag,(9,)),(round(cp[8]*1000,1),ln.get(cp[3])))
                    p.removeBody(x)
            print('CLR',w,name,best,flush=True)
