#!/usr/bin/env python3
"""ROS-free command tracking of the lab-trained and ToddlerBot profiles."""
import sys, math, importlib
import mujoco, numpy as np, yaml
sys.path.insert(0,'/workspace/molar/ros_ws/bumperbot_ws/src/robot_lab_mujoco/python')
KIND=dict(unitree=('unitree_policy','NativeUnitreePolicy'),fourier=('fourier_policy','NativeFourierPolicy'),omni_drive=('omni_drive','NativeOmniDrive'),lab=('lab_policy','NativeLabPolicy'),toddlerbot=('toddlerbot_policy','NativeToddlerBotPolicy'))
COMMANDS=dict(stand=(0,0,0),slow=(.12,0,0),half=(.25,0,0),fast=(.5,0,0),reverse=(-.25,0,0),left=(0,.2,0),right=(0,-.2,0),turn_l=(0,0,.4),turn_r=(0,0,-.4),full=(1,0,0),arc=(.5,0,.5))
# ToddlerBot's policy covers 0.1 m/s, 0.05 m/s sideways and 1 rad/s.
TODDLERBOT=dict(stand=(0,0,0),slow=(.05,0,0),full=(.1,0,0),reverse=(-.1,0,0),left=(0,.05,0),right=(0,-.05,0),turn_l=(0,0,.4),turn_r=(0,0,-.4),spin_l=(0,0,1),spin_r=(0,0,-1),arc=(.1,0,.4))
def yaw(q): return math.atan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]**2+q[3]**2))
prof=yaml.safe_load(open(sys.argv[1]+'/installed/robots.yaml'))['robots']
for r in sys.argv[2:]:
    pr=prof[r]; kind=yaml.safe_load(open(pr['locomotion_policy_config'])).get('controller','unitree')
    mod=importlib.import_module('robot_lab_mujoco.'+KIND[kind][0]); C=getattr(mod,KIND[kind][1])
    for name,cmd in (TODDLERBOT if kind=='toddlerbot' else COMMANDS).items():
        spec=mujoco.MjSpec.from_file(pr['native_mjcf'])
        spec.worldbody.add_geom(name='floor',type=mujoco.mjtGeom.mjGEOM_PLANE,size=[0,0,.05],friction=[1,.005,.0001],
            contype=1,conaffinity=1)  # v0's default class would leave the floor without contacts
        m=spec.compile(); d=mujoco.MjData(m)
        c=C(m,d,pr['locomotion_policy_config'],pr['native_mjcf']); 
        if kind=='toddlerbot': mujoco.mj_resetDataKeyframe(m,d,0)
        d.qpos[c.qpos]=c.nominal; mujoco.mj_forward(m,d)
        v=[];h=[]; every=max(1,round(.02/m.opt.timestep)); T=12
        for i in range(round(T/m.opt.timestep)):
            if i%every==0: c.receive(*(cmd if d.time>=2 else (0,0,0)))
            c.before_step(); mujoco.mj_step(m,d); c.after_step()
            if c.fault: break
            if d.time>7:
                a=yaw(d.qpos[3:7]); q=d.qvel; v.append([math.cos(a)*q[0]+math.sin(a)*q[1],-math.sin(a)*q[0]+math.cos(a)*q[1],q[5]]); h.append(d.qpos[2])
        print('%-26s %-8s %-14s mean %s h %s %s t=%.1f'%(r,name,cmd,np.mean(v,0).round(3) if v else None,(round(min(h),3),round(max(h),3)) if h else None,c.fault,d.time),flush=True)
