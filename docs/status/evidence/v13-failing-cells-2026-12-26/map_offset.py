"""Pose that maximises AMCL's likelihood field for ideal scans of nav_obstacle taken at recorded true poses.

Usage: map_offset.py <lidar range in metres> <folder with *waffle_nav*.trace.json> [nav_obstacle map folder]
"""
import xml.etree.ElementTree as ET, numpy as np, cv2, yaml, glob, json, math, os, sys
b=sys.argv[3] if len(sys.argv)>3 else 'src/robot_lab_maps/maps/nav_obstacle'; w=glob.glob(b+'/worlds/*.world')[0]
y=yaml.safe_load(open(b+'/maps/map.yaml')); im=cv2.imread(b+'/maps/'+y['image'],0)[::-1]; r=y['resolution']; ox,oy=y['origin'][:2]
occ=(255-im)/255.>y['occupied_thresh']; H,W=occ.shape
dist=cv2.distanceTransform((~occ).astype(np.uint8),cv2.DIST_L2,5)*r
boxes=[]
for mod in ET.parse(w).getroot().iter('model'):
    for l in mod.iter('link'):
        for c in l.iter('collision'):
            s=c.findtext('geometry/box/size')
            if not s: continue
            T=[[float(v) for v in (p or '0 0 0 0 0 0').split()] for p in (mod.findtext('pose'),l.findtext('pose'),c.findtext('pose'))]
            s=[float(v) for v in s.split()]; x,yy,z=(sum(t[k] for t in T) for k in range(3)); a=sum(t[5] for t in T)
            if z-s[2]/2<.2<z+s[2]/2: boxes.append((x,yy,a,s[0]/2,s[1]/2))
print('boxes',len(boxes),'lidar range',sys.argv[1])
RM=float(sys.argv[1]); A=np.linspace(-math.pi,math.pi,360,endpoint=False)
def scan(px,py):
    best=np.full(360,np.inf)
    for x,yy,a,hx,hy in boxes:
        c,s=math.cos(a),math.sin(a); lx,ly=c*(px-x)+s*(py-yy),-s*(px-x)+c*(py-yy)
        dx,dy=np.cos(A-a),np.sin(A-a)
        with np.errstate(divide='ignore',invalid='ignore'):
            t1,t2=(-hx-lx)/dx,(hx-lx)/dx; u1,u2=(-hy-ly)/dy,(hy-ly)/dy
        lo=np.maximum(np.minimum(t1,t2),np.minimum(u1,u2)); hi=np.minimum(np.maximum(t1,t2),np.maximum(u1,u2))
        t=np.where((lo<=hi)&(lo>0),lo,np.inf); best=np.minimum(best,t)
    return best
D=np.arange(-.12,.121,.01)
def best(px,py,shift):
    d=scan(px,py); k=d<RM; hx,hy=px+d[k]*np.cos(A[k]),py+d[k]*np.sin(A[k])
    if k.sum()<30: return None
    V=[]
    for ex in D:
        for ey in D:
            i=np.floor((hx+ex-ox)/r+shift).astype(int); j=np.floor((hy+ey-oy)/r+shift).astype(int)
            ok=(i>=0)&(i<W)&(j>=0)&(j<H); z=np.where(ok,dist[np.clip(j,0,H-1),np.clip(i,0,W-1)],2.)
            V.append((.5*np.exp(-z*z/(2*.2**2))+.5/RM)**3)
    V=np.array(V).sum(1); m=np.exp((V-V.max())*8); m/=m.sum(); G=np.array([(a,b) for a in D for b in D]); return m@G
P=[]
for f in sorted(glob.glob(sys.argv[2]+'/*waffle_nav*.trace.json')): P+=[(s['x'],s['y']) for s in json.load(open(f))['samples'][::600]]
P=P[::max(1,len(P)//60)]
for name,shift in (('AMCL rounding (+0.5 cell)',.5),('cell-corner convention',0.)):
    q=np.array([e for e in (best(*p,shift) for p in P) if e is not None]); print(name,'n',len(q),'mean',q.mean(0).round(3),'sd',q.std(0).round(3))
