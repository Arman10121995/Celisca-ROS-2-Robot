"""Isaac grasp candidates for grasp_probe.py (system Python). usage: grasp_variants.py <screen> <out.json>

screen thumb2: the bench grasp with THJ1 flexed 0 to 0.2 rad (thumb1's passes), the block at the world pose and
1 mm off in x and y, through set-down, the default release (grasp joints to Home at once) and the raise.
screen thumb1: the bench grasp, then its squeeze stage with the thumb pushed further toward the block: THJ5, THJ4
and THJ2 by 0.05 rad past the bench's 0.1 rad margins (Isaac now tracks within 0.002 rad) and THJ1 flexed."""
import itertools, json, sys
from robot_lab_utils.shadow_bench import GRASP_SECONDS, GRASP_STAGES

LOWER, LIFT, HOLD = [{'hand_lift': 0.}, 2.], [{'hand_lift': .05}, 2.], [{}, 3.]


def plan(stages):
    return [LOWER, *([dict(s), sec] for s, sec in zip(stages, GRASP_SECONDS)), LIFT, HOLD]


candidates = [dict(tag='bench', stages=plan(GRASP_STAGES))]
if sys.argv[1] == 'thumb1':
    for th5, th4, th2, th1 in itertools.product((.947, 1.), (1.121, 1.17), (-.598, -.648), (-.161, 0., .2)):
        squeeze = dict(GRASP_STAGES[1], THJ5=th5, THJ4=th4, THJ2=th2, THJ1=th1)
        candidates.append(dict(tag='t5=%g,t4=%g,t2=%g,t1=%g' % (th5, th4, th2, th1), stages=plan((GRASP_STAGES[0], squeeze))))
if sys.argv[1] == 'thumb2':
    opened = {name: 0. for name in GRASP_STAGES[0]}
    for th1, offset in itertools.product((0., .05, .1, .15, .2), ((0, 0), (.001, 0), (-.001, 0), (0, .001), (0, -.001))):
        squeeze = dict(GRASP_STAGES[1], THJ1=th1)
        stages = plan((GRASP_STAGES[0], squeeze)) + [[{'hand_lift': 0.}, 2.], [opened, 6.], [{'hand_lift': .1}, 2.]]
        candidates.append(dict(tag='t1=%g,dx=%g,dy=%g' % (th1, *offset), stages=stages, release=True,
                               block_offset=[offset[0], offset[1], 0.]))
    candidates = candidates[1:]
json.dump(dict(candidates=candidates), open(sys.argv[2], 'w'))
print(len(candidates))
