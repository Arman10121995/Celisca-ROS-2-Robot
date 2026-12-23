"""Three-stage LEAP closes (thumb swung in but clear, fingers fold, thumb flexes): PyBullet at the source mass."""
import itertools, sys, multiprocessing as mp; sys.path.insert(0, __file__.rsplit('/',1)[0])
def init():
    global d,b
    import pybullet as p, design as d; from robot_lab_utils import leap_bench as b
    p.connect(p.DIRECT)
FULL=[(m,x,y) for m in (1.,.5) for x in (0.,-.003,.003) for y in (0.,-.003,.003)]
QUICK=[(1.,0.,0.),(1.,-.003,.003),(1.,.003,-.003),(.5,-.003,0.),(.5,.003,0.)]
def one(a):
    (pre,fold,fin,roll,dist),(mu,dx,dy)=a
    s=({'joint_12':1.57,'joint_13':roll,'joint_14':pre,'joint_15':0.},
       {**{'joint_%d'%j:fold for j in (1,5,9)},**{'joint_%d'%j:0. for j in (2,6,10)},**{'joint_%d'%j:dist for j in (3,7,11)}},
       {'joint_14':fin})
    hold=[(g,t,h) for g,t,h in zip(b.RELEASE_STAGES,b.RELEASE_SECONDS,b.RELEASE_HOLD)]
    try: r=d.run({**s[0],**s[1],**s[2]},cube=(.063+dx,.02+dy,.04),post=.012,gap=.0052,stages=s,close_s=(6.,7.,3.),release=hold,mu_hand=mu)
    except AssertionError as e: return a,dict(ok=False,failed=['FAULT '+str(e)[-12:]],grasp_shift=9,hold_tilt=9,release=9)
    return a,r
def score(cands,variants):
    n={c:[] for c in cands}
    for (c,v),r in pool.imap_unordered(one,[(c,v) for c in cands for v in variants]): n[c].append((v,r))
    out=sorted(((sum(r['ok'] for _,r in rs),c,rs) for c,rs in n.items()),key=lambda t:-t[0])
    for k,c,rs in out[:15]: print(k,'/',len(variants),c,'tilt %.3f shift %.4f'%(max(r['hold_tilt'] for _,r in rs),max(r['grasp_shift'] for _,r in rs)),[(v,r['failed']) for v,r in rs if not r['ok']][:4],flush=True)
    return out
if __name__=='__main__':
    with mp.Pool(8,init) as pool:
        out=score(list(itertools.product((0.,.12),(1.6,1.7,1.8,1.85),(.25,.35,.5),(0.,.15,.3),(0.,.2))),QUICK)
        print('FULL',flush=True); score([c for k,c,_ in out[:10]],FULL)
