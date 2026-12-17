"""Robustness of the search-3 passes (2026-12-17): each candidate over block placement +-3 mm in x and y and hand
friction 0.5 and 1.0 (18 variants), on the 12 mm post. usage: robust.py <out.jsonl>"""
import itertools, json, sys
from multiprocessing import Pool


def one(args):
    import design, pybullet as p
    if not p.isConnected(): p.connect(p.DIRECT)
    m, t14, post, dx, dy, mu_hand = args
    fingers = {}
    for base in (1, 5, 9):
        fingers.update({'joint_%d' % base: m, 'joint_%d' % (base+1): 0., 'joint_%d' % (base+2): 0.})
    thumb = {'joint_12': 1.57, 'joint_14': t14, 'joint_15': 0.}
    try:
        r = design.run(dict(fingers, **thumb), cube=(.063+dx, .02+dy, .04), stages=(thumb, fingers), close_s=(6., 7.),
                       post=post, mu_hand=mu_hand)
    except AssertionError as error:
        r = dict(ok=False, error=str(error))
    return dict(args=args, **r)


if __name__ == '__main__':
    grid = list(itertools.product((1.7, 1.85, 2.), (.25, .3, .35), (.012,), (-.003, 0., .003), (-.003, 0., .003), (.5, 1.)))
    with open(sys.argv[1], 'w') as out, Pool(4) as pool:
        for r in pool.imap_unordered(one, grid):
            out.write(json.dumps(r)+'\n'); out.flush()
