"""Truth translation per radian while the command turns in place: TRACE..."""
import json,sys,math,os,numpy as np
for f in sys.argv[1:]:
    d=json.load(open(f)); s=d['samples']; c=d['commands']
    t=np.array([q['stamp_s'] for q in s]); X=np.array([(q['x'],q['y'],q['yaw']) for q in s]); X[:,2]=np.unwrap(X[:,2])
    ct=np.array([q['stamp_s'] for q in c]); C=np.array([(q['vx'],q['wz']) for q in c])
    spin=(abs(C[:,0])<1e-3)&(abs(C[:,1])>.03); out=[]
    i=0
    while i<len(c):
        if spin[i]:
            j=i
            while j+1<len(c) and spin[j+1] and np.sign(C[j+1,1])==np.sign(C[i,1]): j+=1
            if ct[j]-ct[i]>2:
                a,b=np.searchsorted(t,[ct[i],ct[j]]); b=min(b,len(t)-1); dy=X[b,2]-X[a,2]; h=X[a:b+1]
                v=np.diff(h[:,:2],axis=0); path=np.hypot(*v.T).sum(); m=h[:-1,2]
                bx=(np.cos(m)*v[:,0]+np.sin(m)*v[:,1]).sum(); by=(-np.sin(m)*v[:,0]+np.cos(m)*v[:,1]).sum()
                out.append((ct[j]-ct[i],np.mean(C[i:j+1,1]),dy,math.hypot(*(X[b,:2]-X[a,:2])),bx,by))
            i=j+1
        else: i+=1
    print(os.path.basename(f)[:46]); 
    T=np.array(out)
    if len(T): print('   n %d turned %.1f rad, body fwd/left per rad %+.3f %+.3f, rate/cmd %.2f'%(len(T),abs(T[:,2]).sum(),T[:,4].sum()/abs(T[:,2]).sum(),(T[:,5]*np.sign(T[:,2])).sum()/abs(T[:,2]).sum(),abs(T[:,2]).sum()/abs(T[:,0]*T[:,1]).sum()))
    if '-v' in os.environ.get('V',''): [print('     %.1fs cmd %+.2f turn %+.2f moved %.3f fwd %+.3f left %+.3f'%tuple(o)) for o in out]
