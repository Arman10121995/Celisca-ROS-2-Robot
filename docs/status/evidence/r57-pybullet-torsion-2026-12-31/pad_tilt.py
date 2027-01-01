"""Pad tilt and gap during the carry, from the finger angles in the arm receipts given as arguments."""
import sys,json,numpy as np
from padfk import fk
N=['robotiq_140_finger_joint','robotiq_140_right_outer_knuckle_joint','robotiq_140_left_inner_knuckle_joint','robotiq_140_right_inner_knuckle_joint','robotiq_140_left_inner_finger_joint','robotiq_140_right_inner_finger_joint']
import padfk
for j in padfk.J.values():   # measured angles, not the mimic
    m=j.find('mimic')
    if m is not None and 'robotiq' in j.get('name'): j.remove(m)
def pads(f):
    q=dict(zip(N,f)); I=np.linalg.inv(fk('fer_link7',q)); out=[]
    for s in ('left','right'):
        M=I@fk(f'robotiq_140_{s}_inner_finger',q)
        c=np.array([0,.0457554,-.0272203]); P=[]
        for y in (-.035,.035):
            for z in (-.00375,.00375): P.append((M@np.r_[c+[0,y,z],1])[:3])
        out.append(np.array(P))
    return out
def info(f):
    A,B=pads(f); d=(A.mean(0)-B.mean(0)); d[2]=0; d/=np.linalg.norm(d)
    r=[]
    for P,s in ((A,-1),(B,1)):
        u=s*P@d                       # inward coordinate
        base=[max((u[i],P[i,2]) for i in k) for k in ((0,1),(2,3))]
        (u0,z0),(u1,z1)=sorted(base,key=lambda t:t[1])
        r.append((np.degrees(np.arctan2(u1-u0,z1-z0)),z0,z1,u0,u1))
    return r
if __name__=='__main__':
    for q in (.0,.1,.19,.4,.6): print('exact',q,[(round(a,2),round(z0,4),round(z1,4)) for a,z0,z1,_,_ in info([q]*6)])
    for fn in sys.argv[1:]:
        cy=json.load(open(fn))['cycles']; print(fn)
        for i,c in enumerate(cy):
            tr=[t for t in c['result'].get('trace',[]) if t['stage']=='over_support']
            if not tr: continue
            t=tr[len(tr)//2]; r=info(t['fingers'])
            print(i+1,'err',round(1000*(c['error_m'] or float('nan')),1),'fingers',[round(v,3) for v in t['fingers']],'pad tilt deg (+ = closed at tip)',[round(a[0],2) for a in r],'gap tip/top mm',round(-1000*(r[0][4]+r[1][4]),1),round(-1000*(r[0][3]+r[1][3]),1))
