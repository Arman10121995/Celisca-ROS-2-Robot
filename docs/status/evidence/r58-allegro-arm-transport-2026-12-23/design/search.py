"""Three-stage Allegro closes (thumb swung in but clear, fingers fold, thumb flexes) on a plate and stem: PyBullet."""
import itertools, sys, json, multiprocessing as mp; sys.path.insert(0, __file__.rsplit('/',1)[0])
def init():
    global d,b
    import pybullet as p, design as d; from robot_lab_utils import allegro_bench as b
    p.connect(p.DIRECT)
FULL=[(m,x,y) for m in (1.,.5) for x in (0.,-.003,.003) for y in (0.,-.003,.003)]
QUICK=[(1.,-.003,.003),(1.,.003,-.003),(.5,-.003,0.),(.5,.003,0.)]
F=((1,2,3),(5,6,7),(9,10,11)); J='joint_%d_0'
def stages(c):
    fold,mid,dist,swing,roll,pre,fin,tip,x=c
    return ({J%12:swing,J%13:roll,J%14:pre,J%15:0.},
            {J%j:v for f in F for j,v in zip(f,(fold,mid,dist))},
            {J%14:fin,J%15:tip})
def one(a):
    c,(mu,dx,dy)=a; s=stages(c)
    rel=((tuple(J%j for f in F for j in f),4.,(J%13,J%14,J%15)),((J%14,J%15),3.),((J%12,J%13),4.))
    try: r=d.run({**s[0],**s[1],**s[2]},module='allegro_bench',cube=(c[-1]+dx,dy,.05),post=.024,stem=(0.,0.),stages=s,close_s=(6.,7.,5.),release=rel,mu_hand=mu)
    except AssertionError as e: return a,dict(ok=False,failed=['FAULT '+str(e)[-14:]],grasp_shift=9,hold_tilt=9,release=9)
    return a,r
def score(pool,cands,variants):
    n={c:[] for c in cands}
    for (c,v),r in pool.imap_unordered(one,[(c,v) for c in cands for v in variants]): n[c].append((v,r))
    out=sorted(((sum(r['ok'] for _,r in rs),c,rs) for c,rs in n.items()),key=lambda t:(-t[0],max(r['hold_tilt'] for _,r in t[2])))
    for k,c,rs in out[:15]: print(k,'/',len(variants),c,'tilt %.3f shift %.4f release %.4f'%tuple(max(r[q] for _,r in rs) for q in ('hold_tilt','grasp_shift','release')),rs[0][1].get('ped_contacts'),rs[0][1].get('closed_joints') if k else '',[(v,r['failed']) for v,r in rs if not r['ok']][:4],flush=True)
    return out
if __name__=='__main__':
    c0=list(itertools.product((1.5,1.6),(0.,.3),(0.,.3),(.8,1.2),(.2,.5),(0.,),(.6,.9,1.2),(.3,1.),(.07,.08)))
    with mp.Pool(8,init) as pool:
        print(len(c0),'nominal',flush=True); out=score(pool,c0,[(1.,0.,0.)])
        good=[c for k,c,_ in out if k][:40]
        print('QUICK',len(good),flush=True)
        if good:
            out=score(pool,good,QUICK); print('FULL',flush=True); score(pool,[c for k,c,_ in out[:8]],FULL)
