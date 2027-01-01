"""The speed at which the G1 steps back to its goal, from the sidestep probes of the simulators in the round.

python3 choose_speed.py PROBE.json...   prints the lowest speed at which every direction covers at least half of the
commanded distance on every simulator; exits 1 if there is none.
"""
import json, sys

share = {}
for path in sys.argv[1:]:
    probe = json.load(open(path))
    if probe['error']:
        sys.exit('%s: %s' % (path, probe['error']))
    for row in probe['rows']:
        share.setdefault(row['speed'], []).append(row['along_3s'] / (3 * row['speed']))
for speed in sorted(share):
    print('%.1f m/s covers at least %.0f %%' % (speed, 100 * min(share[speed])), file=sys.stderr)
good = [speed for speed in sorted(share) if min(share[speed]) >= .5]
if not good:
    sys.exit('no speed works in every direction')
print(good[0])
