"""Forward/uphill creep of the feet: (odometry step - true step) per second along the uphill direction, by slope and simulator."""
import sys,glob,collections
src=open(sys.argv[0].replace('creep.py','slip.py')).read().split('for b in ar:')
ar=sys.argv[1:]; __file__=sys.argv[0].replace('creep.py','slip.py'); exec(src[0].replace('sys.argv,ar=[sys.argv[0]],sys.argv[1:]',''))
tot=collections.defaultdict(list)
for b in ar:
  for f_ in sorted(glob.glob(b+'/*hills*.bag/*.db3')):
    n=f_.split('/')[-1]; sim=[s for s in ('gazebo','mujoco','isaac','pybullet') if s in n][0]; env='generated_hills_legged' if 'hills_legged' in n else 'generated_hills'
    c=sqlite3.connect(f_);T={k:(i,get_message(t)) for i,k,t in c.execute('select id,name,type from topics')}
    if '/tf' not in T or '/odom/ground_truth' not in T: continue
    st=lambda h:h.stamp.sec+h.stamp.nanosec*1e-9
    rd=lambda k:[de(x,T[k][1]) for x, in c.execute('select data from messages where topic_id=? order by timestamp',(T[k][0],))]
    yaw=lambda q:math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
    g=[(st(m.header),m.pose.pose.position.x,m.pose.pose.position.y,yaw(m.pose.pose.orientation)) for m in rd('/odom/ground_truth')]
    o=[(st(f.header),f.transform.translation.x,f.transform.translation.y,yaw(f.transform.rotation)) for m in rd('/tf') for f in m.transforms if f.header.frame_id.endswith('odom') and 'map' not in f.header.frame_id]
    if len(o)<50: continue
    g.sort();o.sort();gt=[q[0] for q in g];ot=[q[0] for q in o]
    def at(L,K,t):
        i=min(max(1,bisect.bisect_left(K,t)),len(L)-1);a,b_=L[i-1],L[i];u=(t-a[0])/max(1e-9,b_[0]-a[0]);d=math.atan2(math.sin(b_[3]-a[3]),math.cos(b_[3]-a[3]))
        return (t,a[1]+u*(b_[1]-a[1]),a[2]+u*(b_[2]-a[2]),a[3]+u*d)
    t=max(gt[0],ot[0])+1;e=min(gt[-1],ot[-1])
    while t<e-1:
        a,a2,q,q2=at(g,gt,t),at(g,gt,t+1),at(o,ot,t),at(o,ot,t+1)
        body=lambda a,b_:(math.cos(a[3])*(b_[1]-a[1])+math.sin(a[3])*(b_[2]-a[2]),-math.sin(a[3])*(b_[1]-a[1])+math.cos(a[3])*(b_[2]-a[2]))
        A,B=body(a,a2),body(q,q2); s,gr=slope(env,(a[1]+a2[1])/2,(a[2]+a2[2])/2); m=math.hypot(*gr)
        if m>1e-3:
            ux,uy=(math.cos(a[3])*gr[0]+math.sin(a[3])*gr[1])/m,(-math.sin(a[3])*gr[0]+math.cos(a[3])*gr[1])/m
            tot[(n.split('_')[1],sim,int(s//5)*5)].append((B[0]-A[0])*ux+(B[1]-A[1])*uy)
        t+=1
for k,v in sorted(tot.items()): print(k[0].ljust(4),k[1].ljust(9),'%2d-%2d deg'%(k[2],k[2]+5),'n %4d'%len(v),'creep downhill mm/s median %5.1f mean %5.1f'%(1000*np.median(v),1000*np.mean(v)))
