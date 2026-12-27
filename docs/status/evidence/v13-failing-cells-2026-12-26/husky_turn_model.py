"""Husky as a planar body on four wheels: which point does it turn about? (simplified model)"""
import numpy as np, sys
M=56.6; I=3.4; A=.256; T=.2854; G=9.81
def run(slip,w=.15,mode='box',com=-.00065*46/56.6,t=12,dt=1e-3,mu=(1.,.5)):
    x=np.array([A,A,-A,-A]); y=np.array([T,-T,T,-T])
    N=M*G/4*(1+np.sign(x)*com/A)                       # load per wheel from the centre of mass
    v=np.zeros(3); th=0; P=np.zeros(2); corr=0.; out=[]
    for k in range(int(t/dt)):
        cmd=w*min(1,k*dt/.2)
        corr+=4*(cmd-v[2])*dt; ws=cmd+np.clip((cmd-v[2])+corr,-3,3)   # yaw feedback on the wheels
        rim=np.where(y>0,-1,1)*ws*T*1.
        # implicit friction: projected Gauss-Seidel on eight constraints
        J=np.zeros((8,3)); J[:4,0]=1; J[:4,2]=-y; J[4:,1]=1; J[4:,2]=x
        b=np.concatenate([rim,np.zeros(4)]); lim=np.concatenate([mu[0]*N,mu[1]*N])*dt
        W=np.diag([1/M,1/M,1/I]); K=J@W@J.T; cfm=np.concatenate([np.full(4,1e-9),np.full(4,slip/dt+1e-9)])
        lam=getattr(run,'lam',np.zeros(8)); lam=np.zeros(8); r0=b-J@v
        for _ in range(60):
            for i in range(8):
                lam[i]+= (r0[i]-K[i]@lam-cfm[i]*lam[i])/(K[i,i]+cfm[i]); lam[i]=np.clip(lam[i],-lim[i],lim[i])
            if mode=='cone':
                n=np.hypot(lam[:4]/lim[:4],lam[4:]/lim[4:]); s=1/np.maximum(n,1); lam[:4]*=s; lam[4:]*=s
        v=v+W@J.T@lam
        v[0]+=v[2]*v[1]*dt; v[1]-=v[2]*v[0]*dt          # body frame
        th+=v[2]*dt; out.append(v.copy())
    o=np.array(out); return o[-1,1]/o[-1,2], o[-1,2]/w, (o[:,1].sum()*dt)/th
if __name__=='__main__':
    for mode,slip in (('box',0),('cone',0),('box',1e-4),('box',3e-4),('box',6e-4),('box',1e-3),('box',2e-3)):
        print(mode,slip,' '.join('w%.2f pivot %+.3f rate %.2f mean %+.3f |'%(w,*run(slip,w,mode,t=6,dt=2e-3)) for w in (.15,.5,1.)),flush=True)
