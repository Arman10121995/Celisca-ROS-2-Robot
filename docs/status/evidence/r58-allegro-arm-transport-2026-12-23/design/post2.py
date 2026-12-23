"""Neighbours of the post.py grasps, searched with hand self-collision on (Isaac) and checked with it off (PyBullet)."""
import sys, itertools, multiprocessing as mp; sys.path.insert(0, __file__.rsplit('/',1)[0])
import search as s
from post import score
if __name__=='__main__':
    c0=[(f,0.,0.,sw,ro,0.,fi,ti,x) for f in (1.45,1.5) for sw in (1.1,1.2,1.3,1.4) for ro in (.2,.25,.3,.4) for fi in (.9,1.) for ti in (.7,.9) for x in (.078,.081)]
    with mp.Pool(8,s.init) as pool:
        print(len(c0),flush=True); out=score(pool,c0,s.QUICK,True,20); best=[c for _,c,_ in out[:12]]
        print('POSTFULL',flush=True)
        for sc in (True,False): score(pool,best,s.FULL,sc,12)
