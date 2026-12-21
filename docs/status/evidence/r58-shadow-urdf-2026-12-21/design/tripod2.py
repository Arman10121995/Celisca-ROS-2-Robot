"""Tripod 2: the first and middle fingertips straddle the block's centre line (spread apart), the thumb opposite it."""
import numpy as np
import ik
from tripod import FPAD, FN, TPAD, TN, PALM_LOW
def design_pose(cx, size, cy, gap, spread=.016, dz_f=0., dz_t=0.):
    cz = PALM_LOW-gap-size/2
    q = {}; err = {}
    for d, y in (('FF', cy+spread/2), ('MF', cy-spread/2)):
        sol, e = ik.solve(d, np.array([cx+size/2, y, cz+dz_f]), np.array([-1., 0, 0]), FPAD, FN, q)
        q.update(sol); err[d] = np.round(e, 1).tolist()
    sol, e = ik.solve('TH', np.array([cx-size/2, cy, cz+dz_t]), np.array([1., 0, 0]), TPAD, TN, q)
    q.update(sol); err['TH'] = np.round(e, 1).tolist()
    return q, err
if __name__ == '__main__':
    import itertools
    for cx, cy, spread in itertools.product((.355, .36, .365), (.02, .025, .03, .035, .04), (.012, .016)):
        q, err = design_pose(cx, .026, cy, .042, spread)
        print(cx, cy, spread, {k: round(float(np.linalg.norm(v[:3])), 1) for k, v in err.items()},
              {k: round(float(q[k]), 2) for k in ('FFJ4', 'MFJ4', 'THJ5', 'THJ4')}, flush=True)
