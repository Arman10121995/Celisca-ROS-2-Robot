"""Print each Gazebo re-check: worst errors, how far the cube crept along the pads, and slow stages."""
import glob
import json
import os

for path in sorted(glob.glob(os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results/recheck/**/*.json'), recursive=True)):
    data = json.load(open(path))
    if 'cycles' not in data:  # a single move
        print('%-62s %s' % (path.split('recheck/')[1], 'passed' if data['passed'] else 'failed'))
        continue
    done = [c for c in data['cycles'] if c.get('error_m') is not None]
    creep, carry, lower, touched = [], [], [], 0
    for cycle in data['cycles']:
        stages = {s['stage']: s for s in (cycle.get('result') or {}).get('stages', []) if 'object_truth' in s}
        offset = {n: s['object_truth'][2] - s['tcp_estimate'][2] for n, s in stages.items()}
        if {'lift', 'over_support'} <= set(offset):
            creep.append(abs(offset['over_support'] - offset['lift'])*1000)
            carry.append(stages['over_support']['seconds'])
        if 'lower' in stages:
            lower.append(stages['lower']['seconds'])
            touched += 'touchdown' in stages['lower']
    print('%-62s %2d/%d  worst %.1f mm %.2f deg  creep max %.1f mm  carry max %.1f s  lower max %.1f s  touchdowns %d' % (
        path.split('recheck/')[1], sum(c['passed'] for c in data['cycles']), len(data['cycles']),
        1000*max(c['error_m'] for c in done), max(c['heading_error_deg'] for c in done),
        max(creep), max(carry), max(lower), touched))
