"""probe_rows.py FILE.txt...: README table rows, one per robot, simulator and speed (worst of the four directions)."""
import re, sys
for path in sys.argv[1:]:
    runs = [re.match(r'(\S+)_(\w+?)\s+([\d.]+) m/s (\w+).*3 s \S+ m \(\s*(-?\d+)%\), across (\S+) m, heading\s+(\S+) deg, after the stop (\S+) m', l)
            for l in open(path)]
    runs = [r.groups() for r in runs if r]
    for speed in sorted({r[2] for r in runs}):
        v = [r for r in runs if r[2] == speed]
        f = lambda i: [abs(float(r[i])) for r in v]
        print('| %s | %s | %s m/s | %d–%d %% | %.2f m | %.0f° | %.2f m |' % (
            v[0][0], v[0][1], speed, min(float(r[4]) for r in v), max(float(r[4]) for r in v), max(f(5)), max(f(6)), max(f(7))))
