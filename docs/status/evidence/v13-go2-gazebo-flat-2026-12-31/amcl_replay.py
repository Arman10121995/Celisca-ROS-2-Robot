"""Replay recorded odometry through an AMCL replica with scans cast from the saved map at the true pose."""
import sys,json,math,glob,sqlite3,bisect,os
import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
from rclpy.serialization import deserialize_message as de
from rosidl_runtime_py.utilities import get_message
R=sys.argv[1]; M='/workspace/molar/ros_ws/bumperbot_ws/src/robot_lab_maps/maps/nav_obstacle/maps/map.pgm'
a=np.asarray(Image.open(M))[::-1]; occ=a<50; print("free",(a>250).sum(),"grey",((a>50)&(a<250)).sum(),"occ",(a<50).sum(),a.shape); H,W=occ.shape; ox,oy,res=-9.5,-9.5,.05
seen=occ.copy(); yy,xx=np.nonzero(occ); wx,wy=ox+(xx+.5)*res,oy+(yy+.5)*res; b=(wx<-.35)&(wx>-1.65)&(abs(wy)<.2); pass
print('occupied',occ.sum(),'seen by lidar',seen.sum())
LOCMAP=os.environ.get('LOCMAP'); occ=seen.copy() if LOCMAP else occ
dist=distance_transform_edt(~occ)*res
def cast(x,y,th,rmax=12.,occ=occ):   # arrays -> first hit range or inf
    r=np.arange(.12,rmax,.025); X=x[...,None]+np.cos(th)[...,None]*r; Y=y[...,None]+np.sin(th)[...,None]*r
    i=np.floor((X-ox)/res).astype(int); j=np.floor((Y-oy)/res).astype(int); ok=(i>=0)&(j>=0)&(i<W)&(j<H)
    h=np.zeros(X.shape,bool); h[ok]=occ[j[ok],i[ok]]
    return np.where(h.any(-1),r[h.argmax(-1)],np.inf)
yaw=lambda q: math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y**2+q.z**2)); wrap=lambda t:(t+np.pi)%(2*np.pi)-np.pi
def load(bag):
    db=sqlite3.connect(glob.glob(bag+'/*.db3')[0]); T={i:(n,get_message(t)) for i,n,t in db.execute('select id,name,type from topics')}
    od=[]
    for i,data in db.execute('select topic_id,data from messages order by timestamp'):
        n,c=T[i]
        if n!='/tf': continue
        for t in de(data,c).transforms:
            if t.header.frame_id.endswith('odom') and 'base' in t.child_frame_id:
                od.append((t.header.stamp.sec+t.header.stamp.nanosec/1e9,t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation)))
    od.sort(); S=json.load(open(bag.replace('.tf.bag','.trace.json')))['samples']
    return np.array(od),np.array([(s['stamp_s'],s['x'],s['y'],s['yaw']) for s in S])
def run(od,tr,seed,model='likelihood',beams=60,sigma=.2,md=.1,ma=.1,al=(.05,.2,.2,.05),n=800,noise=.01):
    g=np.random.default_rng(seed); P=np.zeros((n,3))+tr[0,1:]; P+=g.normal(0,[.5*.0+.1,.1,.05],(n,3)); w=np.ones(n)/n; last=None; E=[]
    ang=np.radians(np.arange(-180,180,1.)); idx=np.arange(0,360,max(1,359//(beams-1)))[:beams]
    t0=max(od[0,0],tr[0,0]);
    for t in np.arange(t0+.2,min(od[-1,0],tr[-1,0]),.2):
        o=od[np.searchsorted(od[:,0],t)-1]; s=tr[min(np.searchsorted(tr[:,0],o[0]),len(tr)-1)]
        if last is None: last=o; first=True
        d=o[1:3]-last[1:3]; dth=wrap(o[3]-last[3])
        if not first and abs(d[0])<=md and abs(d[1])<=md and abs(dth)<=ma:
            pass
        else:
            tn=math.hypot(*d); r1=0. if tn<.01 else wrap(math.atan2(d[1],d[0])-last[3]); r2=wrap(dth-r1)
            m=lambda v:min(abs(wrap(v)),abs(wrap(v+math.pi)))
            a1,a2,a3,a4=al
            h1=wrap(r1-g.normal(0,math.sqrt(a1*m(r1)**2+a2*tn**2),n)); ht=tn-g.normal(0,math.sqrt(a3*tn**2+a4*m(r1)**2+a4*m(r2)**2),n); h2=wrap(r2-g.normal(0,math.sqrt(a1*m(r2)**2+a2*tn**2),n))
            P[:,0]+=ht*np.cos(P[:,2]+h1); P[:,1]+=ht*np.sin(P[:,2]+h1); P[:,2]=wrap(P[:,2]+h1+h2); last=o; first=False
            z=cast(np.full(len(idx),s[1]),np.full(len(idx),s[2]),s[3]+ang[idx],occ=seen); f=np.isfinite(z); z=z[f]+g.normal(0,noise,f.sum()); b=ang[idx][f]
            if len(z):
                if model=='likelihood':
                    X=P[:,:1]+z*np.cos(P[:,2:]+b); Y=P[:,1:2]+z*np.sin(P[:,2:]+b); i=np.floor((X-ox)/res).astype(int); j=np.floor((Y-oy)/res).astype(int)
                    ok=(i>=0)&(j>=0)&(i<W)&(j<H); q=np.full(X.shape,2.); q[ok]=np.minimum(dist[j[ok],i[ok]],2.)
                    pz=.5*np.exp(-q**2/(2*sigma**2))+.5/12
                else:
                    mr=np.minimum(cast(np.repeat(P[:,0:1],len(b),1),np.repeat(P[:,1:2],len(b),1),P[:,2:]+b),12.); e=z-mr
                    pz=.5*np.exp(-e**2/(2*sigma**2))+np.where(e<0,.05*.1*np.exp(-.1*z),0)+.5/12
                w=1+(pz**3).sum(1); w/=w.sum(); P=P[g.choice(n,n,p=w)]
        c=np.cos(P[:,2]).mean(); sn=np.sin(P[:,2]).mean(); off=wrap(o[3]-last[3]); dd=o[1:3]-last[1:3]
        th=math.atan2(sn,c); q=th-last[3]; x=P[:,0].mean()+math.cos(q)*dd[0]-math.sin(q)*dd[1]; y=P[:,1].mean()+math.sin(q)*dd[0]+math.cos(q)*dd[1]
        E.append((math.hypot(x-s[1],y-s[2]),abs(wrap(th+off-s[3]))))
    E=np.array(E); return E
if __name__=='__main__':
    bags=sorted(glob.glob(R)); D=[load(b) for b in bags]
    for b,(od,tr) in zip(bags,D):
        s=tr[np.clip(np.searchsorted(tr[:,0],od[:,0]),0,len(tr)-1)]; e=np.hypot(od[:,1]-s[:,1],od[:,2]-s[:,2]); r=np.degrees(np.abs(wrap(od[:,3]-s[:,3])))
        print(os.path.basename(b)[:-18],'odom only: end %.2f m %.1f deg'%(e[-1],r[-1]))
    for name,kw in dict(now={},a4=dict(al=(.05,.2,.2,.01)),b180a4=dict(beams=180,al=(.05,.2,.2,.01)),b360a4=dict(beams=360,al=(.05,.2,.2,.01)),b180a402=dict(beams=180,al=(.05,.2,.2,.002)),b180a14=dict(beams=180,al=(.02,.1,.2,.01)),b180a34=dict(beams=180,al=(.05,.2,.1,.01))).items():
        if len(sys.argv)>2 and name not in sys.argv[2:]: continue
        A=[];
        for k,(od,tr) in enumerate(D):
            for seed in range(4): A.append(run(od,tr,seed*100+k,n=800,**kw))
        J=[float(e[:,0].max()) for e in A]; print('  runs with a jump over 0.30 m:',sum(v>.3 for v in J),'of',len(J),'max %.2f'%max(J))
        p=[np.percentile(e[:,0],[50,95]).tolist()+[e[-1,0],math.degrees(np.percentile(e[:,1],95))] for e in A]; p=np.array(p)
        print(name,'median %.3f p95 %.3f worst-p95 %.3f end %.3f yaw95 %.1f worst %.1f'%(p[:,0].mean(),p[:,1].mean(),p[:,1].max(),p[:,2].mean(),p[:,3].mean(),p[:,3].max()),flush=True)
