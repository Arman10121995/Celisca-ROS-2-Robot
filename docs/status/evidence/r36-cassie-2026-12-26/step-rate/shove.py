"""Shoves of the lab's Cassie controller over size, direction and gait phase, for step rates 1.0, 1.25 and 1.5."""
import sys, yaml, mujoco, numpy as np
from pathlib import Path
W='/workspace/molar/ros_ws/bumperbot_ws/'; sys.path[:0]=[W+'src/robot_lab_mujoco/python',W+'src/robot_lab_utils']
from robot_lab_mujoco.cassie_policy import NativeCassiePolicy
src=Path(sys.argv[1]); step=float(sys.argv[2]); tmp=Path(sys.argv[3])
c=yaml.safe_load(src.read_text()); native=Path(c['native_model']); c['gait']['step']=step; tmp.mkdir(parents=True,exist_ok=True); f=tmp/('l%s.yaml'%step); f.write_text(yaml.safe_dump(c))
s=mujoco.MjSpec.from_file(str(native)); s.worldbody.add_geom(name='floor',type=mujoco.mjtGeom.mjGEOM_PLANE,size=[0,0,.05],friction=[1,.005,.0001],contype=1,conaffinity=1,condim=3); m=s.compile()
def run(vx,wz,imp,axis,sign,delay):
    d=mujoco.MjData(m); k=NativeCassiePolicy(m,d,f,native); mujoco.mj_resetDataKeyframe(m,d,0); mujoco.mj_forward(m,d)
    for i in range(round(9/.0005)):
        t=i*.0005
        if i%40==0: k.receive(vx if 2<t else 0,0,wz if 2<t else 0,now=None)
        d.xfrc_applied[1,axis]=sign*imp/.1 if 4+delay<=t<4.1+delay else 0
        k.before_step(); mujoco.mj_step(m,d); k.after_step()
        if k.fault: return False
    return True
for imp in (0,10,20,30):
    for name,(vx,wz) in dict(stand=(0,0),walk=(.5,0),fast=(1,0),rev=(-.3,0),turn=(.3,.4)).items():
        got=[run(vx,wz,imp,a,g,h) for a in (0,1) for g in (1,-1) for h in ((0,) if imp==0 else (0,.2,.4,.6))]
        print(step,'%d N s'%imp,name,'%d/%d'%(sum(got),len(got)),flush=True)
