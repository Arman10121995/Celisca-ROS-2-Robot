#!/usr/bin/env python3
"""Kinematic replay of the Go2's drives on nav_obstacle: a route replanned at 1 Hz, Regulated Pure Pursuit and its
one-second collision look-ahead, without and with turning towards the route first (from 45, 30 and 20 degrees).

replay.py recorded DIR...  the first drive of recorded missions, next to what really happened
replay.py random           random starts, headings and goals
"""
import glob,heapq,json,math,sys
from collections import Counter
import numpy as np,yaml
from PIL import Image
from scipy.ndimage import distance_transform_edt as edt,label
R='src/robot_lab_maps/maps/nav_obstacle/maps/'; m=yaml.safe_load(open(R+'map.yaml')); g=np.array(Image.open(R+m['image']).convert('L'))[::-1]
occ=(255-g)/255.>m.get('occupied_thresh',.65); r=m['resolution']; ox,oy=m['origin'][:2]
ys,xs=np.nonzero(occ); P=np.c_[ox+(xs+.5)*r,oy+(ys+.5)*r]
H,W=occ.shape; D=edt(~occ)*r; c=np.where(D<=.18,253.,np.where(D<=.7,252*np.exp(-2*(D-.18)),0)); ok=D>.18
ix=lambda x,y:(int((y-oy)/r),int((x-ox)/r)); NB=[(a,b) for a in(-1,0,1) for b in(-1,0,1) if a or b]
def field(G):
    F=np.full(occ.shape,np.inf); s=ix(*G); F[s]=0; q=[(0,s)]
    while q:
        f,(y,x)=heapq.heappop(q)
        if f>F[y,x]: continue
        for dy,dx in NB:
            u,v=y+dy,x+dx
            if 0<=u<H and 0<=v<W and ok[u,v]:
                g=f+r*math.hypot(dx,dy)*(1+2*c[u,v]/252)
                if g<F[u,v]-1e-9: F[u,v]=g; heapq.heappush(q,(g,(u,v)))
    return F
def route(F,x,y,G):
    a=ix(x,y); p=[(x,y)]
    while F[a]>0 and len(p)<900:
        b=min(((a[0]+dy,a[1]+dx) for dy,dx in NB),key=lambda q:F[q])
        if F[b]>=F[a]: break
        a=b; p.append((ox+(a[1]+.5)*r,oy+(a[0]+.5)*r))
    q=np.array(p); k=np.ones(5)/5
    if len(q)>12:   # the planner's smoother, roughly
        for _ in range(4): q[2:-2]=np.c_[np.convolve(q[:,0],k,'valid'),np.convolve(q[:,1],k,'valid')]
    return q
F0,F1,S0=.36,-.33,.18
e=np.linspace
OUT=np.r_[np.c_[e(F1,F0,15),np.full(15,S0)],np.c_[e(F1,F0,15),np.full(15,-S0)],np.c_[np.full(8,F0),e(-S0,S0,8)],np.c_[np.full(8,F1),e(-S0,S0,8)]]
def hit(x,y,a):
    ca,sa=math.cos(a),math.sin(a); X=x+OUT[:,0]*ca-OUT[:,1]*sa; Y=y+OUT[:,0]*sa+OUT[:,1]*ca
    return occ[((Y-oy)/r).astype(int),((X-ox)/r).astype(int)].any()
def imminent(x,y,a,v,w,car):
    if hit(x,y,a): return True
    dt=r/abs(v) if abs(v)>.01 else r/max(abs(w)*.4,1e-3); x0,y0=x,y; t=dt
    while t<=1.0:
        x+=v*dt*math.cos(a); y+=v*dt*math.sin(a); a+=w*dt; t+=dt
        if math.hypot(x-x0,y-y0)>car: break
        if hit(x,y,a): return True
    return False
def drive(G,rot,mn,start=(-7,-7,-.08),vmax=.4,T=90):
    F=field(G); x,y,a=start; n=0; stuck=0; p=None; dt=.05; clr=9
    for k in range(int(T/dt)):
        if k%20==0: p=route(F,x,y,G)
        i=np.hypot(p[:,0]-x,p[:,1]-y).argmin(); q=p[i:]; d=np.hypot(q[:,0]-x,q[:,1]-y); j=np.nonzero(d>=.8)[0]; cp=q[j[0]] if len(j) else q[-1]
        dx,dy=cp-[x,y]; L=math.hypot(dx,dy); u=dx*math.cos(a)+dy*math.sin(a); s=-dx*math.sin(a)+dy*math.cos(a)
        if math.hypot(G[0]-x,G[1]-y)<.15: return 'ok',n,clr
        ang=math.atan2(s,u); cur=2*s/max(L*L,1e-4); v=vmax
        if rot and abs(ang)>mn: v,w=0,math.copysign(.8,ang)
        else:
            R=1/abs(cur) if abs(cur)>1e-6 else 9
            if R<.5: v=max(.25,v*(1-(.5-R)/.5))
            if L<.8: v=max(.2,v*L/.8)
            w=v*cur
        if imminent(x,y,a,v,w,L):
            stuck+=1; n+=stuck==1; v=w=0
            if stuck*dt>.3: return 'abort %.2f m from start'%math.hypot(x+7,y+7),n,clr
        else: stuck=0
        x+=v*dt*math.cos(a); y+=v*dt*math.sin(a); a+=w*dt
        clr=min(clr,np.hypot(P[:,0]-x,P[:,1]-y).min())
    return 'timeout',n,clr
SETTINGS=dict(off=(False,.785),deg45=(True,.785),deg30=(True,.52),deg20=(True,.35))
def recorded(folders):
    for f in sorted(f for d in folders for f in glob.glob(d+'/*_seed?.json')):
        goal=json.load(open(f))['goal_a']; G=(goal['x'],goal['y']); t=open(f+'.launch.log',errors='ignore').read()
        first=t.split('Begin navigating')[1] if 'Begin navigating' in t else ''
        print(f.split('/')[-2],f.split('/')[-1][:-5],'| real','abort' if 'patience' in first else 'ok',
              *('| %s %s %.2f'%(k,(a:=drive(G,*v))[0],a[2]) for k,v in SETTINGS.items()))
def unseen():
    rng=np.random.default_rng(7); big,_=label(D>.5); Y,X=np.nonzero(big==big[ix(-7,-7)]); res={k:[] for k in SETTINGS}
    for _ in range(60):
        i,j=rng.integers(len(X),size=2); s=(ox+(X[i]+.5)*r,oy+(Y[i]+.5)*r,rng.uniform(-math.pi,math.pi)); G=(ox+(X[j]+.5)*r,oy+(Y[j]+.5)*r)
        if math.hypot(s[0]-G[0],s[1]-G[1])<2: continue
        for k,v in SETTINGS.items(): res[k].append(drive(G,*v,start=s))
    for k,v in res.items():
        print(k,dict(Counter(a[0].split()[0] for a in v)),'of',len(v),'closest: median %.2f lowest %.2f m'%(np.median([a[2] for a in v]),min(a[2] for a in v)))
if __name__=='__main__': unseen() if sys.argv[1]=='random' else recorded(sys.argv[2:])
