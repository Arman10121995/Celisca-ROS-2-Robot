"""LEAP bench grasp on PyBullet at the source mass: finger fold target, thumb flexion, thumb roll."""
import sys, json, itertools; sys.path.insert(0, __file__.rsplit('/',1)[0])
import design as d, pybullet as p
from robot_lab_utils import leap_bench as b
p.connect(p.DIRECT)
HOLD=[(g,s,h) for g,s,h in zip(b.RELEASE_STAGES,b.RELEASE_SECONDS,b.RELEASE_HOLD)]
def go(stages, dx=0., dy=0., mu_hand=1.):
    try: return d.run({**stages[0],**stages[1]}, cube=(.063+dx,.02+dy,.04), post=.012, gap=.0052, stages=stages, close_s=(6.,7.), release=HOLD, mu_hand=mu_hand)
    except AssertionError as e: return dict(fault=str(e))
def show(tag,r):
    if 'fault' in r: return print(tag,'FAULT',r['fault'][-60:],flush=True)
    print(tag, 'ok' if r['ok'] else r['failed'], {k:r[k] for k in ('grasp_shift','rise','hold_slip','hold_tilt','returned','release','end_tilt')}, {k:r['closed_joints'][k] for k in ('joint_1','joint_3','joint_5','joint_7','joint_9','joint_12','joint_13','joint_14','joint_15')}, flush=True)
if __name__=='__main__':
    for massless in (False,True):
        d.state.clear(); d.state['massless']=massless
        show('current massless=%s'%massless, go(b.GRASP_STAGES))
    for fold,thumb,roll in itertools.product((1.65,1.7,1.75,1.8),(.25,.35,.45),(0.,.15,.3)):
        s=(dict(b.GRASP_STAGES[0],joint_13=roll,joint_14=thumb),dict(b.GRASP_STAGES[1],joint_1=fold,joint_5=fold,joint_9=fold))
        show((fold,thumb,roll), go(s))
