"""Allegro bench grasp search for a flatter, more placement-tolerant hold (offline PyBullet, lab contract and motor rule)."""
import itertools, json, math, os, sys
from multiprocessing import Pool

FINGERS = ((1, 2, 3), (5, 6, 7), (9, 10, 11))


def pose_of(prox, mid, rot, th13, thf):
    pose = {}
    for a, b, c in FINGERS:
        pose['joint_%d_0' % a], pose['joint_%d_0' % b], pose['joint_%d_0' % c] = prox, mid, mid
    pose.update(joint_12_0=rot, joint_13_0=th13, joint_14_0=thf, joint_15_0=thf)
    return pose


def judge(r):
    tilt = max(abs(r['held_tilt'][0]), abs(r['held_tilt'][1]))
    shift = math.hypot(*r['grasp_shift'][:2])
    ok = (shift < .010 and abs(r['held_rise'] - .05) < .01 and r['held_support_contacts'] == 0 and tilt < .15
          and abs(r['end'][2]) < .005 and max(abs(r['end_tilt'][0]), abs(r['end_tilt'][1])) < .05)
    return ok, round(tilt, 3)


def work(item):
    params, (dx, dy) = item
    import pybullet as p
    import design
    p.connect(p.DIRECT)
    try:
        r = design.run(pose_of(*params), cube=(.075 + dx, dy, .05), gap=.002, mu_hand=1., staged=True)
        ok, tilt = judge(r)
        return dict(params=params, dx=dx, dy=dy, ok=ok, tilt=tilt, result=r)
    except Exception as exc:
        return dict(params=params, dx=dx, dy=dy, ok=False, error=repr(exc)[:200])
    finally:
        p.disconnect()


if __name__ == '__main__':
    stage, out = sys.argv[1], sys.argv[2]
    if stage == 'grid':
        grid = list(itertools.product((1.3, 1.45, 1.57), (.4, .6, .8), (.7, .8, .95), (.4, .6, .8), (1.2, 1.35, 1.5)))
        items = [(g, (0., 0.)) for g in grid]
    else:
        params = [tuple(json.loads(line)) for line in sys.argv[3:]]
        offsets = [(dx, dy) for dx in (-.006, -.003, 0., .003, .006) for dy in (-.003, 0., .003)]
        items = [(g, o) for g in params for o in offsets]
    with Pool(int(os.environ.get('JOBS', 6))) as pool, open(out, 'w') as handle:
        for row in pool.imap_unordered(work, items):
            handle.write(json.dumps(row) + '\n')
            handle.flush()
