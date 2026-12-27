"""AMCL replica on recorded odometry AND recorded scans of the office runs, with the map of that day and with the table's inner panels added.

Usage, from the workspace: replay_office.py "GLOB of run paths without .json" REPLAYS
"""
import sys,json,math,glob,sqlite3,os,io,subprocess
import numpy as np, trimesh
from PIL import Image
from scipy.ndimage import distance_transform_edt
from rclpy.serialization import deserialize_message as de
from rosidl_runtime_py.utilities import get_message
a=np.asarray(Image.open(io.BytesIO(subprocess.check_output(['git','show','2597dfd5:src/robot_lab_maps/maps/simple_office/maps/map.pgm']))))[::-1]; occ=a<50; grey=(a>50)&(a<250); H,W=occ.shape; ox,oy,res=-3.8,-4.2,.05
f=[g for g in glob.glob('src/robot_lab_models/models/aws_robomaker_residential_CoffeeTable_01/meshes/*') if 'collision' in g.lower()][0]
m=trimesh.load(f,force='mesh'); m.apply_scale(.01); s=trimesh.intersections.mesh_plane(m,[0,0,1],[0,0,.154])[:,:,:2]; X,Y=-s[...,1],-1.5+s[...,0]
panels=occ.copy()
for k in range(len(X)):
    t=np.linspace(0,1,200); i=((X[k,0]+(X[k,1]-X[k,0])*t-ox)/res).astype(int); j=((Y[k,0]+(Y[k,1]-Y[k,0])*t-oy)/res).astype(int); g=grey[j,i]; panels[j[g],i[g]]=True
print('occupied',occ.sum(),'with panels',panels.sum())
DIST={k:distance_transform_edt(~o)*res for k,o in dict(saved=occ,panels=panels).items()}
yaw=lambda q: math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y**2+q.z**2)); wrap=lambda t:(t+np.pi)%(2*np.pi)-np.pi
def load(rep):
    db=sqlite3.connect(glob.glob(rep+'.tf.bag/*.db3')[0]); T={i:(n,get_message(t)) for i,n,t in db.execute('select id,name,type from topics')}; od=[]; sc=[]; am=[]
    for i,d in db.execute('select topic_id,data from messages order by timestamp'):
        n,c=T[i]
        if n=='/tf':
            for t in de(d,c).transforms:
                if t.header.frame_id.endswith('odom') and 'base' in t.child_frame_id: od.append((t.header.stamp.sec+t.header.stamp.nanosec/1e9,t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation)))
        elif n=='/scan':
            q=de(d,c); r=np.array(q.ranges); sc.append((q.header.stamp.sec+q.header.stamp.nanosec/1e9,q.angle_min,q.angle_increment,q.range_min,q.range_max,r))
        elif n=='/amcl_pose':
            q=de(d,c); p=q.pose.pose; am.append((q.header.stamp.sec+q.header.stamp.nanosec/1e9,p.position.x,p.position.y,yaw(p.orientation)))
    od.sort(); S=json.load(open(rep+'.trace.json'))['samples']
    return np.array(od),np.array([(s['stamp_s'],s['x'],s['y'],s['yaw']) for s in S]),sc,am
def at(A,t):
    k=min(max(np.searchsorted(A[:,0],t),1),len(A)-1); p,q=A[k-1],A[k]; u=np.clip((t-p[0])/max(q[0]-p[0],1e-9),0,1); return np.array([p[1]+u*(q[1]-p[1]),p[2]+u*(q[2]-p[2]),p[3]+u*wrap(q[3]-p[3])])
def run(D,seed,map='saved',beams=60,sigma=.2,md=.1,ma=.1,al=(.05,.2,.2,.05),n=1000,zr=.5):
    od,tr,sc,_=D; dist=DIST[map]; g=np.random.default_rng(seed); P=None; last=None; E=[]
    for (t,a0,da,rmin,rmax,r) in sc:
        if t<max(od[0,0],tr[0,0]) or t>min(od[-1,0],tr[-1,0]): continue
        o=at(od,t); s=at(tr,t)
        if P is None: P=np.zeros((n,3))+s+g.normal(0,[.1,.1,.05],(n,3)); last=o; first=True
        d=o[:2]-last[:2]; dth=wrap(o[2]-last[2])
        if first or abs(d[0])>md or abs(d[1])>md or abs(dth)>ma:
            if not first:
                tn=math.hypot(*d); r1=0. if tn<.01 else wrap(math.atan2(d[1],d[0])-last[2]); r2=wrap(dth-r1); mm=lambda v:min(abs(wrap(v)),abs(wrap(v+math.pi))); a1,a2,a3,a4=al
                h1=wrap(r1-g.normal(0,math.sqrt(a1*mm(r1)**2+a2*tn**2),n)); ht=tn-g.normal(0,math.sqrt(a3*tn**2+a4*mm(r1)**2+a4*mm(r2)**2),n); h2=wrap(r2-g.normal(0,math.sqrt(a1*mm(r2)**2+a2*tn**2),n))
                P[:,0]+=ht*np.cos(P[:,2]+h1); P[:,1]+=ht*np.sin(P[:,2]+h1); P[:,2]=wrap(P[:,2]+h1+h2)
            first=False; last=o
            idx=np.arange(0,len(r),max(1,(len(r)-1)//(beams-1))); z=r[idx]; k=np.isfinite(z)&(z<rmax)&(z>rmin); z=z[k]; b=a0+idx[k]*da+math.pi   # lidar is mounted turned by 180 deg
            XX=P[:,:1]+z*np.cos(P[:,2:]+b); YY=P[:,1:2]+z*np.sin(P[:,2:]+b); i=np.floor((XX-ox)/res).astype(int); j=np.floor((YY-oy)/res).astype(int); ok=(i>=0)&(j>=0)&(i<W)&(j<H)
            q=np.full(XX.shape,2.); q[ok]=np.minimum(dist[j[ok],i[ok]],2.); w=1+((.5*np.exp(-q**2/(2*sigma**2))+zr/12)**3).sum(1); w/=w.sum(); P=P[g.choice(n,n,p=w)]
        c,sn=np.cos(P[:,2]).mean(),np.sin(P[:,2]).mean(); dd=o[:2]-last[:2]; th=math.atan2(sn,c); q=th-last[2]
        x=P[:,0].mean()+math.cos(q)*dd[0]-math.sin(q)*dd[1]; y=P[:,1].mean()+math.sin(q)*dd[0]+math.cos(q)*dd[1]
        E.append((math.hypot(x-s[0],y-s[1]),abs(wrap(th+wrap(o[2]-last[2])-s[2]))))
    return np.array(E)
O=dict(beams=360,sigma=.1,md=.05,ma=.05); lo=(.02,.05,.05,.02)
C=dict(default=dict(),default_panels=dict(map='panels'),overlay=O,overlay_panels=dict(O,map='panels'),overlay_lowalpha=dict(O,al=lo),overlay_panels_lowalpha=dict(O,map='panels',al=lo),panels_s2=dict(O,map='panels',sigma=.2),panels_s2_lowalpha=dict(O,map='panels',sigma=.2,al=lo))
if __name__=='__main__':
    reps=sorted(glob.glob(sys.argv[1])); D=[load(r) for r in reps]
    for r,d in zip(reps,D):
        A=np.array([(t,math.hypot(*(np.array(p)-at(d[1],t)[:2])),abs(math.degrees(wrap(y-at(d[1],t)[2])))) for t,*p,y in d[3]]); print(os.path.basename(r)[:-5],'recorded AMCL median %.3f max %.2f yaw max %.1f'%(np.median(A[:,1]),A[:,1].max(),A[:,2].max()),flush=True)
    for name,kw in C.items():
        A=[[run(d,100*s+k,**kw) for s in range(int(sys.argv[2]))] for k,d in enumerate(D)]; F=[e for x in A for e in x]
        p=np.array([(np.median(e[:,0]),np.percentile(e[:,0],95),e[:,0].max(),e[-1,0],math.degrees(np.percentile(e[:,1],95)),math.degrees(e[:,1].max())) for e in F])
        print(f'{name:26s} median {p[:,0].mean():.3f} p95 {p[:,1].mean():.3f} max {p[:,2].max():.2f} >0.25 m: {(p[:,2]>.25).sum()}/{len(p)} end {p[:,3].mean():.3f} yaw95 {p[:,4].mean():.1f} yawmax {p[:,5].max():.1f}',flush=True)
