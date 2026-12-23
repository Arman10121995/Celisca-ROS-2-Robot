"""The three-stage close on the 30 mm posts of allegro_fer_transport, without and with hand self-collision: PyBullet."""
import sys, itertools, multiprocessing as mp; sys.path.insert(0, __file__.rsplit('/',1)[0])
import search as s
def one(a):
    c,(mu,dx,dy),sc=a; st=s.stages(c); J,F=s.J,s.F
    rel=((tuple(J%j for f in F for j in f),4.,(J%13,J%14,J%15)),((J%14,J%15),3.),((J%12,J%13),4.))
    try: r=s.d.run({**st[0],**st[1],**st[2]},module='allegro_bench',cube=(c[-1]+dx,dy,.05),post=.03,stages=st,close_s=(6.,7.,5.),release=rel,mu_hand=mu,self_collision=sc)
    except AssertionError as e: return a,dict(ok=False,failed=['FAULT '+str(e)[-14:]],grasp_shift=9,hold_tilt=9,release=9)
    return a,r
def score(pool,cands,variants,sc,top):
    n={c:[] for c in cands}
    for (c,v,_),r in pool.imap_unordered(one,[(c,v,sc) for c in cands for v in variants]): n[c].append((v,r))
    out=sorted(((sum(r['ok'] for _,r in q),c,q) for c,q in n.items()),key=lambda t:(-t[0],max(r['hold_tilt'] for _,r in t[2])))
    for k,c,q in out[:top]: print('POST sc',int(sc),k,'/',len(variants),c,'tilt %.3f shift %.4f release %.4f'%tuple(max(r[z] for _,r in q) for z in ('hold_tilt','grasp_shift','release')),sorted({t for _,r in q for t in r.get('ped_contacts',())}),[(v,r['failed']) for v,r in q if not r['ok']][:4],flush=True)
    return out
if __name__=='__main__':
    c0=[(f,0.,d,sw,ro,0.,fi,ti,.08) for f in (1.5,1.55) for d in (0.,.3) for sw in (1.1,1.2) for ro in (.2,.3) for fi in (.8,.9) for ti in (.8,1.)]
    with mp.Pool(8,s.init) as pool:
        out=score(pool,c0,s.QUICK,False,15); best=[c for _,c,_ in out[:10]]
        print('POSTFULL',flush=True)
        for sc in (False,True): score(pool,best,s.FULL,sc,10)
