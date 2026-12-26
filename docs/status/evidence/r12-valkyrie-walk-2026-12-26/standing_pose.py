"""Centre of mass over the soles for a few poses, then how long the servo pose alone stands."""
import numpy as np, mujoco
from robot_lab_adapter import legged_training as t
env=t.LeggedTrainingEnv('asset_val_description_valkyrie_sim','walk',num_envs=1,seed=0,threads=1,episode_s=10.0)
m=env.model; d=mujoco.MjData(m)
names=[m.actuator(i).name for i in range(m.nu)]
jid=[m.actuator_trnid[i,0] for i in range(m.nu)]; qa=m.jnt_qposadr[jid]; jn=[m.joint(j).name for j in jid]
def com(hip,knee,ank):
    d.qpos[:]=0; d.qpos[3]=1; d.qpos[2]=1.3
    for a,n in zip(qa,jn): d.qpos[a]=hip if 'HipPitch' in n else knee if 'Knee' in n else ank if 'AnklePitch' in n else 0
    mujoco.mj_forward(m,d); f=[g for g in range(m.ngeom) if m.geom_contype[g] and m.geom_bodyid[g]]
    return d.subtree_com[1][0]-d.geom_xpos[f][:,0].mean(), d.qpos[2]-d.geom_xpos[f][:,2].min()+.032, d.subtree_com[1][2]-d.geom_xpos[f][:,2].min()+.032
for pose in ((-.1,.3,-.2),(-.2,.4,-.2),(-.25,.5,-.25),(-.3,.6,-.3),(-.4,.8,-.4)): print(pose,'com ahead of sole centre %.3f pelvis %.3f com height %.3f'%com(*pose))
def stand(hip,knee,ank,gain=1.):
    z=com(hip,knee,ank)[1]; q=d.qpos.copy(); d2=mujoco.MjData(m); d2.qpos[:]=q; d2.qpos[2]=z+.002
    ctrl=[q[a] for a in qa]
    k=m.actuator_gainprm.copy(),m.actuator_biasprm.copy(); m.actuator_gainprm[:]*=gain; m.actuator_biasprm[:]*=gain
    peak=np.zeros(m.nu); r='stands 6 s'
    for i in range(int(6/m.opt.timestep)):
        d2.ctrl[:]=ctrl; mujoco.mj_step(m,d2); 
        if i*m.opt.timestep<.6: peak=np.maximum(peak,abs(d2.actuator_force))
        if d2.qpos[2]<.7*z: r='falls %.2f s x %.2f y %.2f'%(d2.time,d2.qpos[0],d2.qpos[1]); break
    m.actuator_gainprm[:],m.actuator_biasprm[:]=k
    return r,peak[:6].round(0).tolist()
for pose in ((-.1,.3,-.2),(-.25,.5,-.25),(-.3,.6,-.3)):
    for g in (1,2,4): print(pose,g,stand(*pose,g))
print(names[:6],m.opt.timestep,m.opt.integrator)
