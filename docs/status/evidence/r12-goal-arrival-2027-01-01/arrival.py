"""Estimate and truth at goal B: when the estimate first enters the tolerance, when the last command ends, at rest."""
import sys,glob,sqlite3,math,json,bisect
from rclpy.serialization import deserialize_message as de
from rosidl_runtime_py.utilities import get_message
tol=dict(a1=.15,go2=.15,b2=.15,g1=.12)
for d in sys.argv[1:]:
  for b in sorted(glob.glob(d+'/*hills*.bag/*.db3')):
    j=json.load(open(b.split('.json')[0]+'.json')); s=j['steps'].get('near_obstacle_b') or {}; G=j.get('goal_b') or {}
    if 'final_truth_xy' not in s: continue
    n0=b.split('/')[-1].split('.json')[0].replace('generated_','').replace('_mujoco','').replace('_29dof','')[8:]; R=tol[n0.split('_')[0]]
    c=sqlite3.connect(b);T={n:(i,get_message(t)) for i,n,t in c.execute('select id,name,type from topics')}
    rd=lambda n:[(ts*1e-9,de(x,T[n][1])) for ts,x in c.execute('select timestamp,data from messages where topic_id=? order by timestamp',(T[n][0],))]
    P=lambda n:[(t,m.pose.pose.position.x,m.pose.pose.position.y) for t,m in rd(n)]
    g,e=P('/odom/ground_truth'),P('/terrain_localization/pose'); v=[(t,m.linear.x,m.angular.z) for t,m in rd('/cmd_vel')]
    last=max((t for t,x,w in v if abs(x)+abs(w)>1e-3),default=None)
    D=lambda q:math.hypot(q[1]-G['x'],q[2]-G['y'])
    # last approach: the first time within R + 3 cm after the estimate was last more than 0.5 m away
    far=max((t for t,*p in e if D((t,*p))>.5),default=0); inn=[t for t,*p in e if t>far and D((t,*p))<=R+.01]
    tin=inn[0] if inn else None
    at=lambda L,t:L[min(bisect.bisect([q[0] for q in L],t),len(L)-1)]
    f=lambda t:'est %.2f truth %.2f'%(D(at(e,t)),D(at(g,t))) if t else '-'
    fwd=sum(x*.05 for t,x,w in v if tin and t>=tin); turn=sum(abs(w)*.05 for t,x,w in v if tin and t>=tin)
    print('%-22s %-5s| enter %s | cmd end +%.1fs %s | rest est %.2f truth %.2f | after entry fwd %.2f m turn %.1f rad'%(n0,'pass' if D(g[-1])<=.25 else 'FAIL',f(tin),last-(tin or last),f(last),D(e[-1]),D(g[-1]),fwd,turn))
