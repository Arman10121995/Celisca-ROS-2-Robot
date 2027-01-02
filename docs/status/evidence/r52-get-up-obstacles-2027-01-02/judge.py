#!/usr/bin/env python3
"""Count the falls of this round: judge.py RUN_FOLDER. Rules are in README.md."""
import json
import os
import sys

FOLDER = sys.argv[1]


def report(tag):
    """Result of one run, or None if it left no report."""
    try:
        with open(os.path.join(FOLDER, tag + '.json')) as stream:
            return json.load(stream)
    except (OSError, ValueError):
        return None


def word(r):
    if r is None or 'fell' not in r:
        return 'no report'
    if not r['fell']:
        return 'never fell'
    retries = sum(s.get('to') == 'retry' for s in r['controller'].get('switches') or [])
    return '%s, %d retries%s' % ('up' if r['passed'] else 'DOWN', retries,
                                 ', %.1f s' % r['time_to_get_up_s'] if r.get('got_up') else '')


totals = {}
for sim in ('mujoco', 'isaac'):
    for place in ('wall', 'corner', 'block', 'stairs'):
        for yaw in ('0.0', '1.57', '3.14'):
            pair = [report('g1_%s_%s_%s_yaw%s' % (hand, sim, place, yaw)) for hand in ('present', 'changed')]
            counts = all(r and r.get('fell') for r in pair)
            print('%-7s %-7s %-5s %-28s %-28s%s' % (sim, place, yaw, *map(word, pair),
                                                    '' if counts else ' not counted'))
            if counts:
                n = totals.setdefault(sim, [0, 0, 0])
                n[0] += 1
                n[1] += pair[0]['passed']
                n[2] += pair[1]['passed']
for sim, n in totals.items():
    print('%s: of %d falls the present hand-over stood up from %d, the changed one from %d' % (sim, *n))
if totals:
    print('the change', 'STAYS' if sum(n[2] for n in totals.values()) >= sum(n[1] for n in totals.values()) else 'GOES')
for sim in ('mujoco', 'isaac', 'gazebo'):
    print('go2 %-7s' % sim, '; '.join('%s %s' % (place, word(report('go2_%s_%s' % (sim, place))))
                                      for place in ('open', 'wall', 'corner', 'block', 'stairs', 'slope')))
