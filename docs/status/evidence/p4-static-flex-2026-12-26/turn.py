import os,sys,math,json,hashlib
import mujoco as mj
import numpy as np
from pathlib import Path
from compare_static_flex import _wheel_channels,StaticFlexStep,StaticFlexCulling,configure_world_midphase
out=Path(__file__).parent
scene=out/'dataset_hospital-1.xml'
model=mj.MjModel.from_xml_path(str(scene))
configure_world_midphase(model,'auto')
channels=_wheel_channels(model)
data=mj.MjData(model)
culling=StaticFlexCulling(model,data)
initial=int(model.opt.integrator)
rows=[]
for method in (initial, int(mj.mjtIntegrator.mjINT_IMPLICITFAST)):
 model.opt.integrator=method
 for rate in (.15,-.15):
  culling.restore(model)
  mj.mj_resetData(model,data)
  data.qpos[:7]=[7.715,16.284,.06,math.cos(.08),0.,0.,math.sin(.08)]
  mj.mj_forward(model,data)
  reuse=StaticFlexStep(mj,model,data)
  speeds=[];loads=[];states=[]
  for i in range(1600):
   for j,((motor,body),sign) in enumerate(zip(channels,(-1,1))):
    data.ctrl[motor]=sign*min(1.,max(0.,(data.time-.6)/.1))*rate*.15/.06
   culling.update(model,data);reuse.step(model,data)
   if i>=599:
    speeds.append([data.qvel[model.jnt_dofadr[model.actuator_trnid[m,0]]] for m,_ in channels])
    loads.append(data.actuator_force.copy());states.append(data.qpos[:7].copy())
  states=np.asarray(states)
  headings=np.unwrap(2*np.arctan2(states[:,6],states[:,3]))
  row=dict(integrator=method,rate=rate,interval_s=1000*model.opt.timestep,turn_rad=float(headings[-1]-headings[0]),drift_m=float(np.linalg.norm(states[-1,:2]-states[0,:2])),
           wheel_mean_rad_s=np.mean(speeds,axis=0).tolist(),wheel_std_rad_s=np.std(speeds,axis=0).tolist(),
           peak_actuator_force_Nm=np.max(np.abs(loads),axis=0).tolist(),reuse_calls=int(reuse.reused))
  rows.append(row); print(row,flush=True)
(out/'turn.json').write_text(json.dumps(dict(scene=str(scene),xml_sha256=hashlib.sha256(scene.read_bytes()).hexdigest(),mujoco=mj.mj_versionString(),robot='labbot',rows=rows),indent=2,allow_nan=False)+'\n')
