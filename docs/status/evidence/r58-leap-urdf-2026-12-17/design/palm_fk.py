"""Lowest palm collision corner at the lowest lift by URDF forward kinematics (numpy only), cross-checking palm.py."""
import itertools, json, sys, numpy as np, xml.etree.ElementTree as ET, design


def T(xyz, rpy):
    r, p_, y = rpy; cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p_), np.sin(p_), np.cos(y), np.sin(y)
    R = np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr], [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = xyz; return M


def origin(element):
    o = element.find('origin')
    return T([float(v) for v in (o.get('xyz') if o is not None else '0 0 0').split()],
             [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()])


doc = ET.fromstring(design.load('leap_bench')['desc'])
joints = {j.find('child').get('link'): j for j in doc.findall('joint')}
def world(link):
    M = np.eye(4)
    while link in joints:
        M = origin(joints[link]) @ M; link = joints[link].find('parent').get('link')
    return M
palm = next(l for l in doc.findall('link') if l.get('name') == 'palm_lower')
low = 9.
for collision in palm.findall('collision'):
    half = np.array([float(v) for v in collision.find('geometry/box').get('size').split()])/2
    M = world('palm_lower') @ origin(collision)
    for signs in itertools.product((-1, 1), repeat=3):
        low = min(low, (M @ np.append(half*signs, 1))[2])
open(sys.argv[1], 'w').write(json.dumps(dict(palm_low_fk=round(low, 5))))
