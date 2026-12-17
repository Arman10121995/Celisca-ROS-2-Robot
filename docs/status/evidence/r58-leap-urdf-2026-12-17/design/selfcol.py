"""Self-collision check (2026-12-17): on Isaac the folding index finger met the thumb and forced joint_12 to 1.90 and
joint_13 to its limit. The harness with self-collision, nominal placement and -6 mm y (the Isaac push), for the
chosen grasp and for lower index MCP targets. usage: selfcol.py <out.jsonl>"""
import itertools, json, sys
from multiprocessing import Pool
FINGERS = tuple('joint_%d' % i for i in range(12))
RELEASE = ((FINGERS, 4., ('joint_14', 'joint_15')), (('joint_14', 'joint_15'), 3.), (('joint_12', 'joint_13'), 4.))


def one(args):
    import design, pybullet as p
    if not p.isConnected(): p.connect(p.DIRECT)
    index, dx, dy, mu_hand, selfc = args
    fingers = {}
    for base in (1, 5, 9):
        fingers.update({'joint_%d' % base: index if base == 1 else 1.85, 'joint_%d' % (base+1): 0., 'joint_%d' % (base+2): 0.})
    thumb = {'joint_12': 1.57, 'joint_14': .25, 'joint_15': 0.}
    try:
        r = design.run(dict(fingers, **thumb), cube=(.063+dx, .02+dy, .04), stages=(thumb, fingers), close_s=(6., 7.),
                       post=.012, mu_hand=mu_hand, release=RELEASE, self_collision=selfc)
    except AssertionError as error:
        r = dict(ok=False, error=str(error))
    return dict(args=args, **r)


if __name__ == '__main__':
    grid = [(1.85, 0., 0., 1., False), (1.85, 0., 0., 1., True), (1.85, 0., -.006, 1., True)]
    grid += list(itertools.product((1.6, 1.65, 1.7), (-.003, 0., .003), (-.006, -.003, 0., .003), (.5, 1.), (True,)))
    with open(sys.argv[1], 'w') as out, Pool(4) as pool:
        for r in pool.imap_unordered(one, grid):
            out.write(json.dumps(r)+'\n'); out.flush()
