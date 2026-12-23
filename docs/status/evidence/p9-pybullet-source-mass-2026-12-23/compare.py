#!/usr/bin/env python3
"""Tabulate a before/after drive round: compare.py RUN_DIR"""
import json
import sys
from pathlib import Path

for before in sorted(Path(sys.argv[1]).glob('*-before.json')):
    robot = before.name[:-len('-before.json')]
    after = before.with_name(robot + '-after.json')
    if not after.exists():
        continue
    old, new = (json.loads(f.read_text()) for f in (before, after))
    if 'phases' not in old or 'phases' not in new:
        print(robot, 'before', old.get('error'), 'after', new.get('error'))
        continue
    for a, b in zip(old['phases'], new['phases']):
        print('%-28s %-14s %-12s' % (robot, a['phase'], a['command']), *(
            '%s %6.3f -> %6.3f' % (k, a['measured'][k], b['measured'][k]) for k in ('vx', 'vy', 'wz')))
