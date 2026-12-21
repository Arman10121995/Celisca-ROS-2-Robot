"""Geometric tripod: digit pads on opposite faces of a block, by least squares over each digit's chain."""
import json, sys, numpy as np, pybullet as p
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R
import design
if not p.isConnected(): p.connect(p.DIRECT)
s = design.load('shadow_bench'); cfg = s['cfg']
r = p.loadURDF(str(s['path']), useFixedBase=True, flags=p.URDF_USE_INERTIA_FROM_FILE)
idx = {p.getJointInfo(r, i)[1].decode(): i for i in range(p.getNumJoints(r))}
link = {p.getJointInfo(r, i)[12].decode(): i for i in range(p.getNumJoints(r))}
CHAINS = dict(FF=('FFJ4', 'FFJ3', 'FFJ2', 'FFJ1'), MF=('MFJ4', 'MFJ3', 'MFJ2', 'MFJ1'), RF=('RFJ4', 'RFJ3', 'RFJ2', 'RFJ1'),
              TH=('THJ5', 'THJ4', 'THJ3', 'THJ2', 'THJ1'))
MARGIN = .1   # targets stay this far inside every limit: a pad loaded onto a soft stop trips the 0.01 rad bound
DISTAL = dict(FF='ffdistal', MF='mfdistal', RF='rfdistal', TH='thdistal')


def reset(q):
    for n, v in cfg['home'].items(): p.resetJointState(r, idx[n], q.get(n, v))
    p.resetJointState(r, idx['hand_lift'], q.get('hand_lift', 0.))


def frame(name):
    st = p.getLinkState(r, link[name], computeForwardKinematics=True)
    return np.array(st[4]), R.from_quat(st[5]).as_matrix()


def pad(digit, q, pad_local, normal_local):
    reset(q); pos, rot = frame(DISTAL[digit])
    return pos + rot @ pad_local, rot @ normal_local


def solve(digit, target, normal, pad_local, normal_local, q0, w=.02):
    names = CHAINS[digit]
    lo = [cfg['joints'][n]['lower']+MARGIN for n in names]; hi = [cfg['joints'][n]['upper']-MARGIN for n in names]
    def f(x):
        q = dict(q0, **dict(zip(names, x))); pt, nm = pad(digit, q, pad_local, normal_local)
        return np.concatenate([(pt-target)*1000, (nm-normal)*w*1000])
    x0 = np.clip([q0.get(n, 0.) for n in names], lo, hi)
    best = None
    for start in (x0, (np.array(lo)+np.array(hi))/2, np.array(hi)*.6):
        res = least_squares(f, start, bounds=(lo, hi), diff_step=1e-3)
        if best is None or res.cost < best.cost: best = res
    return dict(zip(names, best.x)), f(best.x)


if __name__ == '__main__':
    reset({})
    # pad side of each distal in its own frame: the flexion side (+x here = toward palm after flexion) -- find it
    for d in DISTAL:
        q = {CHAINS[d][-1]: 0.}; pos0, rot0 = frame(DISTAL[d])
        axis = p.getJointInfo(r, idx[CHAINS[d][-1]])[13]
        print(d, 'distal z', np.round(rot0[:, 2], 2), 'J1 axis(local)', axis)
