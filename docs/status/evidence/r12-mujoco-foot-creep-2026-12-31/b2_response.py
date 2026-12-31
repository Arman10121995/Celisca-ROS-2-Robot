"""B2: measured forward speed against the command, by command and by slope along the walking direction."""
import sys,glob,collections
src=open('docs/status/evidence/r12-mujoco-foot-creep-2026-12-31/slip.py').read().split('for b in ar:')
ar=sys.argv[1:]; __file__='docs/status/evidence/r12-mujoco-foot-creep-2026-12-31/slip.py'; exec(src[0].replace('sys.argv,ar=[sys.argv[0]],sys.argv[1:]',''))
st=lambda h:h.stamp.sec+h.stamp.nanosec*1e-9
yaw=lambda q:math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
tot=collections.defaultdict(list)
for f_ in ar:
    n=f_.split('/')[-1]; sim='isaac' if 'isaac' in n else 'mujoco'; env='generated_hills_legged'; flat='hills' not in n
    c=sqlite3.connect(f_);T={k:(i,get_message(t)) for i,k,t in c.execute('select id,name,type from topics')}
    if '/cmd_vel' not in T or '/odom/ground_truth' not in T: continue
    # cmd_vel has no stamp: use receive time of both, and the header time of truth for the speed
    rd=lambda k:[(ts*1e-9,de(x,T[k][1])) for ts,x in c.execute('select timestamp,data from messages where topic_id=? order by timestamp',(T[k][0],))]
    g=[(t,st(m.header),m.pose.pose.position.x,m.pose.pose.position.y,yaw(m.pose.pose.orientation)) for t,m in rd('/odom/ground_truth')]
    v=[(t,m.linear.x,m.angular.z) for t,m in rd('/cmd_vel')]; gt=[q[0] for q in g]; vt=[q[0] for q in v]
    i=0
    while i<len(g)-1:
        j=i
        while j<len(g)-1 and g[j][1]-g[i][1]<1.: j+=1
        a,b=g[i],g[j]; dt=b[1]-a[1]
        w=v[max(0,bisect.bisect_left(vt,a[0]-.5*(b[0]-a[0]))-1):bisect.bisect_right(vt,b[0])]
        i=j
        if dt<.9 or dt>1.3 or not w: continue
        x=[q[1] for q in w]
        if max(x)-min(x)>.05 or max(abs(q[2]) for q in w)>.3 or min(x)<.05: continue
        f=(math.cos(a[4])*(b[2]-a[2])+math.sin(a[4])*(b[3]-a[3]))/dt
        if flat: up=0
        else:
            s,gr=slope(env,(a[2]+b[2])/2,(a[3]+b[3])/2); up=math.degrees(math.atan(math.cos(a[4])*gr[0]+math.sin(a[4])*gr[1]))
        tot[(sim,round(np.mean(x)*10)/10,int(np.clip(round(up/6)*6,-18,18)))].append(f)
for k,x in sorted(tot.items()):
    if len(x)>5: print('%-7s cmd %.1f slope along %+3d deg  n %3d  speed median %.2f  p10 %.2f  standing %2.0f%%'%(*k,len(x),np.median(x),np.percentile(x,10),100*np.mean(np.abs(x)<.05)))
