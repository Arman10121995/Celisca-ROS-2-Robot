"""AMCL error and clearance of true and estimated pose along a recorded nav_obstacle mission."""
import sys; B=sys.argv[1]; sys.argv=['x',B]
import importlib.util; sp=importlib.util.spec_from_file_location('r',__file__.replace('amcl_error','amcl_replay')); r=importlib.util.module_from_spec(sp); sp.loader.exec_module(r)
import numpy as np, sqlite3,glob,math
db=sqlite3.connect(glob.glob(B+'/*.db3')[0]); T={i:(n,r.get_message(t)) for i,n,t in db.execute('select id,name,type from topics')}
mo=[]
for i,data in db.execute('select topic_id,data from messages order by timestamp'):
    n,c=T[i]
    if n!='/tf': continue
    for t in r.de(data,c).transforms:
        if t.header.frame_id.endswith('map'): q=t.transform; mo.append((t.header.stamp.sec+t.header.stamp.nanosec/1e9,q.translation.x,q.translation.y,r.yaw(q.rotation)))
mo=np.array(sorted(mo)); od,tr=r.load(B); L=0
clr=lambda x,y: r.dist[int((y-r.oy)/r.res),int((x-r.ox)/r.res)]
for t in np.arange(tr[0,0]+1,min(tr[-1,0],od[-1,0]),2.):
    m=mo[max(0,np.searchsorted(mo[:,0],t)-1)]; o=od[np.searchsorted(od[:,0],t)-1]; s=tr[np.searchsorted(tr[:,0],t)-1]
    x=m[1]+math.cos(m[3])*o[1]-math.sin(m[3])*o[2]; y=m[2]+math.sin(m[3])*o[1]+math.cos(m[3])*o[2]
    print('%.0f truth %.2f %.2f %4.0f  err %+.2f %+.2f yaw %+.1f  clear true %.2f est %.2f'%(t,*s[1:3],math.degrees(s[3]),x-s[1],y-s[2],math.degrees(r.wrap(m[3]+o[3]-s[3])),clr(*s[1:3]),clr(x,y)))
