"""Closed-loop replica of the DWB critics on the two-room map, to find standstills."""
import sys, math, heapq, subprocess
import numpy as np, cv2
from scipy.ndimage import distance_transform_edt as edt
# The map as the rounds used it; the second room was enlarged afterwards.
PGM=subprocess.check_output(['git','show','a5155436:src/robot_lab_maps/maps/mobile_fetch_lab_rooms/maps/map.pgm'])
occ=np.flipud(cv2.imdecode(np.frombuffer(PGM,np.uint8),0))<100; RES=.05; ORG=(-4.,-2.); H,W=occ.shape
dist=edt(~occ)*RES; R=.34; INF=.55
cost=np.where(occ,254,np.where(dist<=R,253,np.where(dist<=INF,252*np.exp(-3.*(dist-R)),0)))
cell=lambda x,y:(int((y-ORG[1])/RES),int((x-ORG[0])/RES))
def plan(s,g):
    a,b=cell(*s),cell(*g); best={a:0.}; came={}; q=[(0,a)]
    while q:
        _,c=heapq.heappop(q)
        if c==b: break
        for di in(-1,0,1):
            for dj in(-1,0,1):
                n=(c[0]+di,c[1]+dj)
                if n==c or not(0<=n[0]<H and 0<=n[1]<W) or cost[n]>=253: continue
                w=best[c]+math.hypot(di,dj)*(1+3.*cost[n]/252)
                if w<best.get(n,1e9): best[n]=w; came[n]=c; heapq.heappush(q,(w+math.hypot(n[0]-b[0],n[1]-b[1]),n))
    p=[b]
    while p[-1]!=a: p.append(came[p[-1]])
    P=np.array([(ORG[0]+(j+.5)*RES,ORG[1]+(i+.5)*RES) for i,j in p[::-1]])
    for _ in range(30): P[1:-1]=.5*P[1:-1]+.25*(P[:-2]+P[2:])
    return P
def run(cfg,start,goal,T=70):
    c=dict(vmin=0.,vmax=.2,wmax=.4,av=.2,aw=.5,sim=1.7,nv=20,nw=20,pd=32,gd=24,pa=32,ga=24,fp=.1,bo=.02); c.update(cfg)
    x,y,th=start; v=w=0.; tr=[]; P=plan((x,y),goal); t=0; k=.5*RES
    X,Y=np.meshgrid(np.arange(60),np.arange(60))
    while t<T:
        if abs(t-round(t))<1e-6: P=plan((x,y),goal)
        i0=np.argmin(np.hypot(*(P-[x,y]).T)); L=P[i0:]; far=np.nonzero(np.hypot(*(L-[x,y]).T)>1.45)[0]
        if len(far): L=L[:far[0]]
        if math.hypot(x-goal[0],y-goal[1])<.1: return 'arrived %.0f s'%t,tr
        ox,oy=x-1.5,y-1.5
        sx,sy=((L-[ox,oy])/RES).astype(int).T.clip(0,59)
        man=lambda xs,ys:np.min(np.abs(X[...,None]-xs)+np.abs(Y[...,None]-ys),-1)
        gp=L[-1]; an=math.atan2(gp[1]-y,gp[0]-x); gs=gp+c['fp']*np.array([math.cos(an),math.sin(an)])
        mp=man(sx,sy); f=lambda q:((q-[ox,oy])/RES).astype(int).clip(0,59)
        a_,b_=f(gp); mg=np.abs(X-a_)+np.abs(Y-b_); a_,b_=f(gs); mga=np.abs(X-a_)+np.abs(Y-b_)
        s=c['sim']
        vs=np.unique(np.append(np.linspace(max(c['vmin'],v-c['av']*s),min(c['vmax'],v+c['av']*s),c['nv']),0.))
        ws=np.unique(np.append(np.linspace(max(-c['wmax'],w-c['aw']*s),min(c['wmax'],w+c['aw']*s),c['nw']),0.))
        V,Om=[m.ravel() for m in np.meshgrid(vs,ws)]
        n=17; dt=s/n; px=np.full(V.shape,x); py=np.full(V.shape,y); pt=np.full(V.shape,th); cv=np.full(V.shape,v); cw=np.full(V.shape,w); ob=np.zeros(V.shape)
        for _ in range(n):
            cv+=np.clip(V-cv,-c['av']*dt,c['av']*dt); cw+=np.clip(Om-cw,-c['aw']*dt,c['aw']*dt)
            px+=cv*np.cos(pt)*dt; py+=cv*np.sin(pt)*dt; pt+=cw*dt
            ob=np.maximum(ob,cost[((py-ORG[1])/RES).astype(int).clip(0,H-1),((px-ORG[0])/RES).astype(int).clip(0,W-1)])
        def at(m,d=0.):
            i=((px+d*np.cos(pt)-ox)/RES).astype(int).clip(0,59); j=((py+d*np.sin(pt)-oy)/RES).astype(int).clip(0,59); return m[j,i]
        J=k*(c['pd']*at(mp)+c['gd']*at(mg)+c['pa']*at(mp,c['fp'])+c['ga']*at(mga,c['fp']))+c['bo']*ob+np.where(ob>=253,1e6,0)
        b=np.argmin(J); 
        for _ in range(4):
            v+=np.clip(V[b]-v,-.05*c['av'],.05*c['av']); w+=np.clip(Om[b]-w,-.05*c['aw'],.05*c['aw'])
            x+=v*math.cos(th)*.05; y+=v*math.sin(th)*.05; th+=w*.05
        t=round(t+.2,3); tr.append((t,x,y,th,v,w))
    return 'stalled at (%.2f, %.2f, %.2f)'%(x,y,th),tr
G=(1.03,3.55)
starts=[(.99,-.3,1.57),(.6,.6,2.0),(.26,.83,1.68),(.12,1.44,1.84),(-.01,1.46,2.14),(.31,1.35,2.74),(.0,1.0,1.57)]
cfgs={'preset':{},'sim3':dict(sim=3.),'gd/ga 12':dict(gd=12,ga=12),'gd/ga 6':dict(gd=6,ga=6),'fp .325':dict(fp=.325),'back -.1':dict(vmin=-.1),
 'gd12 fp.325':dict(gd=12,ga=12,fp=.325),'nav2 (24/24 fp.1)':dict(pd=32,pa=32,gd=24,ga=0,fp=.1),'pd64':dict(pd=64,pa=64),'gd8 sim2.5':dict(gd=8,ga=8,sim=2.5),'ga0 gd24 sim3':dict(ga=0,sim=3.)}
if __name__=='__main__':
    for n,c in cfgs.items():
        print(n,' | '.join(run(c,s,G)[0].replace('stalled at','STALL') for s in starts),flush=True)
