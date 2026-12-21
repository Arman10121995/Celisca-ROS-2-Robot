import sys, json, numpy as np, pybullet as p
sys.path.insert(0,'.')
import design
p.connect(p.DIRECT)
s=design.load('shadow_bench'); cfg=s['cfg']
r=p.loadURDF(str(s['path']),useFixedBase=True,flags=p.URDF_USE_INERTIA_FROM_FILE)
idx={p.getJointInfo(r,i)[1].decode():i for i in range(p.getNumJoints(r))}
names={i:p.getJointInfo(r,i)[12].decode() for i in range(p.getNumJoints(r))}
q=json.loads(sys.argv[1]) if len(sys.argv)>1 else {}
for n,v in cfg['home'].items(): p.resetJointState(r,idx[n],q.get(n,v))
p.resetJointState(r,idx['hand_lift'],q.get('hand_lift',0.))
tot=0
for i,n in names.items():
    m=p.getDynamicsInfo(r,i)[0]; tot+=m
    if n in ('forearm','wrist','palm','ffproximal','ffmiddle','ffdistal','thbase','thproximal','thmiddle','thdistal','lfmetacarpal') or len(sys.argv)>2:
        a=p.getAABB(r,i); print('%-12s m=%.3f aabb'%(n,m), np.round(a[0],4), np.round(a[1],4))
print('total mass',round(tot,3))
