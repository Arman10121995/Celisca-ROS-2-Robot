import sys, numpy as np, pybullet as p
from scipy.spatial.transform import Rotation as R
SRC='/workspace/molar/robot_lab_runtime/external_assets/sources/dex_urdf_vendor/f5e7132f22108164577fea4c25ef99b5cc0e1900/robots/hands/shadow_hand/shadow_hand_right.urdf'
p.connect(p.DIRECT)
r=p.loadURDF(SRC,useFixedBase=True)
links={p.getJointInfo(r,i)[12].decode():i for i in range(p.getNumJoints(r))}
joints={p.getJointInfo(r,i)[1].decode():i for i in range(p.getNumJoints(r))}
def show(q={}):
    for n,i in joints.items(): p.resetJointState(r,i,q.get(n,0.))
    for n in ('forearm','wrist','palm','ffknuckle','ffmiddle','fftip','mftip','rftip','lftip','thbase','thproximal','thmiddle','thtip'):
        if n=='forearm': pos,o=p.getBasePositionAndOrientation(r) if n not in links else p.getLinkState(r,links[n])[4:6]
        else: s=p.getLinkState(r,links[n],computeForwardKinematics=True); pos,o=s[4],s[5]
        print('%-11s'%n, np.round(pos,4), 'z->',np.round(R.from_quat(o).as_matrix()[:,2],2),'y->',np.round(R.from_quat(o).as_matrix()[:,1],2))
    a=p.getAABB(r,links['palm']); print('palm aabb',np.round(a,4))
show()
print('--- curled'); show(dict(FFJ3=1.2,MFJ3=1.2,RFJ3=1.2,THJ5=1.,THJ4=1.2))
