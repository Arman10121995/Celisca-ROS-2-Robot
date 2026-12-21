"""Render the bench at a pose with an optional block: view.py '<pose>' out.png [cx cy size]"""
import sys, json, numpy as np, pybullet as p, cv2
import design
p.connect(p.DIRECT)
s=design.load('shadow_bench'); cfg=s['cfg']
r=p.loadURDF(str(s['path']),useFixedBase=True,flags=p.URDF_USE_INERTIA_FROM_FILE)
idx={p.getJointInfo(r,i)[1].decode():i for i in range(p.getNumJoints(r))}
q=json.loads(sys.argv[1])
for n,v in cfg['home'].items(): p.resetJointState(r,idx[n],q.get(n,v))
p.resetJointState(r,idx['hand_lift'],q.get('hand_lift',0.))
if len(sys.argv)>3:
    cx,cy,size=map(float,sys.argv[3:6]); top=.2867-.002
    p.createMultiBody(0,-1,p.createVisualShape(p.GEOM_BOX,halfExtents=[size/2]*3,rgbaColor=[.9,.3,.1,.8]),basePosition=[cx,cy,top-size/2])
    p.createMultiBody(0,-1,p.createVisualShape(p.GEOM_BOX,halfExtents=[.006,.006,(top-size)/2],rgbaColor=[.4,.4,.4,1]),basePosition=[cx,cy,(top-size)/2])
imgs=[]
for eye in ([0.34,-0.45,0.27],[0.75,0.02,0.27],[0.34,0.0,0.75],[0.6,-0.35,0.12]):
    V=p.computeViewMatrix(eye,[0.34,0.02,0.27],[0,0,1] if eye[2]<.5 else [1,0,0])
    P=p.computeProjectionMatrixFOV(30,1.,.05,3)
    w,h,rgb,_,_=p.getCameraImage(400,400,V,P,renderer=p.ER_TINY_RENDERER)
    imgs.append(np.array(rgb,dtype=np.uint8).reshape(h,w,4)[:,:,:3])
cv2.imwrite(sys.argv[2],cv2.cvtColor(np.hstack(imgs),cv2.COLOR_RGB2BGR))
