"""Static joint loads and link positions of the hanging Valkyrie (numpy only)."""
import math, sys, xml.etree.ElementTree as ET, numpy as np
r=ET.parse('/workspace/molar/robot_lab_runtime/external_assets/models/asset_val_description_valkyrie_sim/24b61c71c07e831a55c5bac1e8d3e2ee83ff9b99/model.urdf').getroot()
def vec(s): return np.array([float(x) for x in (s or '0 0 0').split()])
def rpy(v):
    a,b,c=v; ca,sa,cb,sb,cc,sc=math.cos(a),math.sin(a),math.cos(b),math.sin(b),math.cos(c),math.sin(c)
    return np.array([[cc*cb,cc*sb*sa-sc*ca,cc*sb*ca+sc*sa],[sc*cb,sc*sb*sa+cc*ca,sc*sb*ca-cc*sa],[-sb,cb*sa,cb*ca]])
def rot(a,t):
    a=a/np.linalg.norm(a);K=np.array([[0,-a[2],a[1]],[a[2],0,-a[0]],[-a[1],a[0],0]]);return np.eye(3)+math.sin(t)*K+(1-math.cos(t))*K@K
M={};
for l in r.findall('link'):
    i=l.find('inertial')
    if i is not None: M[l.get('name')]=(float(i.find('mass').get('value')),vec(i.find('origin').get('xyz')) if i.find('origin') is not None else np.zeros(3))
J=[]
for j in r.findall('joint'):
    o=j.find('origin');l=j.find('limit')
    J.append(dict(n=j.get('name'),t=j.get('type'),p=j.find('parent').get('link'),c=j.find('child').get('link'),x=vec(o.get('xyz')) if o is not None else np.zeros(3),R=rpy(vec(o.get('rpy')) if o is not None else np.zeros(3)),
      a=vec(j.find('axis').get('xyz')) if j.find('axis') is not None else np.array([1.,0,0]),lim=None if l is None else tuple(float(l.get(k,0)) for k in('lower','upper','effort'))))
kids={}
for j in J: kids.setdefault(j['p'],[]).append(j)
def fk(q):
    T={'pelvis':(np.eye(3),np.zeros(3))};A={};st=['pelvis']
    while st:
        p=st.pop();R,x=T[p]
        for j in kids.get(p,[]):
            Rj=R@j['R'];xj=x+R@j['x'];A[j['n']]=(xj,Rj@(j['a']/np.linalg.norm(j['a'])))
            if j['t']!='fixed': Rj=Rj@rot(j['a'],q.get(j['n'],0.))
            T[j['c']]=(Rj,xj);st.append(j['c'])
    return T,A
def below(l):
    out=[l]
    for j in kids.get(l,[]): out+=below(j['c'])
    return out
B={j['n']:below(j['c']) for j in J}
def loads(q):
    T,A=fk(q);o={}
    for j in J:
        if j['t']!='revolute':continue
        x,a=A[j['n']];t=0
        for l in B[j['n']]:
            if l in M:
                R,y=T[l];m,c=M[l];t+=np.dot(a,np.cross(y+R@c-x,[0,0,-9.81*m]))
        o[j['n']]=t
    return o
rev=[j for j in J if j['t']=='revolute']
if __name__=='__main__':
    T,_=fk({})
    for l in('head','leftPalm','rightPalm','leftElbowPitchLink','leftFoot','rightFoot','leftAnklePitchLink','torso'): print(l,T[l][1].round(3))
    z=loads({})
    rng=np.random.default_rng(0);worst=dict.fromkeys(z,0.)
    # each branch sampled independently of the others
    for _ in range(1500):
        q={j['n']:rng.uniform(*j['lim'][:2]) for j in rev}
        for n,t in loads(q).items(): worst[n]=max(worst[n],abs(t))
    for j in rev:
        n=j['n'];e=j['lim'][2]
        if n.startswith('left') and ('Finger' in n or 'Thumb' in n or 'Pinky' in n): continue
        print('%-26s zero %7.2f  worst %7.2f  limit %5.0f  share %.2f'%(n,z[n],worst[n],e,worst[n]/e))
