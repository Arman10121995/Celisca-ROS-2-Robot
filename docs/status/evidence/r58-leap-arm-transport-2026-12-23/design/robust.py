"""LEAP grasp candidates over block placement +-3 mm and hand friction .5/1, PyBullet at the source mass."""
import itertools, sys; sys.path.insert(0, __file__.rsplit('/',1)[0])
from sweep import go, b, d
CASES=[tuple(map(float,a.split(','))) for a in sys.argv[1:]]
for fold,thumb,roll in CASES:
    s=(dict(b.GRASP_STAGES[0],joint_13=roll,joint_14=thumb),dict(b.GRASP_STAGES[1],joint_1=fold,joint_5=fold,joint_9=fold))
    ok=0; worst=dict(grasp_shift=0.,hold_tilt=0.,release=0.)
    for mu,dx,dy in itertools.product((1.,.5),(0.,-.003,.003),(0.,-.003,.003)):
        r=go(s,dx,dy,mu)
        if r.get('ok'):
            ok+=1
            for k in worst: worst[k]=max(worst[k],r[k])
        else: print((fold,thumb,roll),'mu',mu,'dx',dx,'dy',dy,r.get('fault','')[-40:] or (r['failed'],r['grasp_shift'],r['hold_tilt'],r['release']),flush=True)
    print('CASE',(fold,thumb,roll),ok,'/18',worst,flush=True)
