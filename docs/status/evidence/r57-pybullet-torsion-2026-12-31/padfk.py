"""Pad geometry of the 2F-140 against the tool point, from the URDF only."""
import glob, sys, xml.etree.ElementTree as ET, numpy as np
U=glob.glob('/workspace/molar/robot_lab_runtime/external_assets/models/asset_robotiq140_fer/*/robot.urdf')[0]
r=ET.parse(U).getroot()
def T(o):
    M=np.eye(4)
    if o is None: return M
    x=[float(v) for v in (o.get('xyz') or '0 0 0').split()]; a,b,c=[float(v) for v in (o.get('rpy') or '0 0 0').split()]
    Rx=np.array([[1,0,0],[0,np.cos(a),-np.sin(a)],[0,np.sin(a),np.cos(a)]]);Ry=np.array([[np.cos(b),0,np.sin(b)],[0,1,0],[-np.sin(b),0,np.cos(b)]]);Rz=np.array([[np.cos(c),-np.sin(c),0],[np.sin(c),np.cos(c),0],[0,0,1]])
    M[:3,:3]=Rz@Ry@Rx; M[:3,3]=x; return M
J={j.find('child').get('link'):j for j in r.findall('joint')}
def fk(link,q):
    M=np.eye(4)
    while link in J:
        j=J[link]; A=T(j.find('origin')); m=j.find('mimic'); n=j.get('name'); v=0
        if j.get('type')!='fixed':
            v=q.get(n,0.) if m is None else float(m.get('multiplier',1))*q.get(m.get('joint'),0.)+float(m.get('offset',0))
            k=np.array([float(t) for t in j.find('axis').get('xyz').split()]); K=np.array([[0,-k[2],k[1]],[k[2],0,-k[0]],[-k[1],k[0],0]])
            R=np.eye(4); R[:3,:3]=np.eye(3)+np.sin(v)*K+(1-np.cos(v))*K@K; A=A@R
        M=A@M; link=j.find('parent').get('link')
    return M
if __name__=='__main__':
    for l in r.findall('link'):
        if 'robotiq' in l.get('name'):
            for c in l.findall('collision'):
                g=c.find('geometry')[0]; print(l.get('name'),g.tag,g.attrib,c.find('origin').attrib if c.find('origin') is not None else '')
    for n,j in J.items():
        if 'robotiq' in j.get('name') and j.get('type')!='fixed': print(j.get('name'),j.get('type'),j.find('mimic').attrib if j.find('mimic') is not None else '')
