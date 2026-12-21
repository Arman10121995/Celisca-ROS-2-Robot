import sys, json, numpy as np
import ik
FPAD, FN = np.array([0, -.007, .018]), np.array([0, -1., 0])
TPAD, TN = np.array([0, -.0085, .020]), np.array([0, -1., 0])
PALM_LOW = .2867
def design_pose(cx, size, cy=.022, dz_f=-.005, dz_t=0., gap=.002):
    cz = PALM_LOW-gap-size/2
    q = {}; err = {}
    for d, y in (('FF', .033), ('MF', .011)):
        sol, e = ik.solve(d, np.array([cx+size/2, y, cz+dz_f]), np.array([-1., 0, 0]), FPAD, FN, q)
        q.update(sol); err[d] = np.round(e, 1).tolist()
    sol, e = ik.solve('TH', np.array([cx-size/2, cy, cz+dz_t]), np.array([1., 0, 0]), TPAD, TN, q)
    q.update(sol); err['TH'] = np.round(e, 1).tolist()
    return q, err
if __name__ == '__main__':
    for size in (.03, .035, .04):
        for cx in (.30, .31, .32, .33):
            q, err = design_pose(cx, size)
            print(size, cx, {k: [round(float(np.linalg.norm(v[:3])),1), round(float(np.linalg.norm(v[3:])),1)] for k, v in err.items()},
                  {k: round(float(v), 2) for k, v in q.items()})
