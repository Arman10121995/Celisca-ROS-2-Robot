"""Closed-loop replica of Nav2 Humble's RPP on the enlarged two-room map.

Checks the path that made DWB stand still before the doorway, for the base
outline Stretch 3 uses and for TIAGo's loaded outline. Straight wheels, no
sensor noise except a constant pose offset; not a simulator run.
"""
import math, sys
from pathlib import Path
import numpy as np, cv2
HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1] / 'r59-rooms-fetch-2026-12-26'))
import dwbdoor as dwb                      # planner and DWB critics of the first round
ROOT = HERE.parents[4]
occ = np.flipud(cv2.imread(str(ROOT / 'src/robot_lab_maps/maps/mobile_fetch_lab_rooms/maps/map.pgm'), 0)) < 100
dist = dwb.edt(~occ) * dwb.RES
circle = lambda r: [(r * math.cos(a), r * math.sin(a)) for a in np.linspace(0, 2 * math.pi, 16, endpoint=False)]


def costmap(radius, inflation):
    dwb.occ, dwb.dist, dwb.R, dwb.INF = occ, dist, radius, inflation
    dwb.cost = np.where(occ, 254, np.where(dist <= radius, 253, np.where(dist <= inflation, 252 * np.exp(-3. * (dist - radius)), 0)))


def outline(points, step=.025):
    """The polygon's edge as points, like FootprintCollisionChecker's line walk."""
    loop = np.array(points + points[:1], float)
    return np.concatenate([np.linspace(a, b, max(2, int(np.hypot(*(b - a)) / step) + 1)) for a, b in zip(loop[:-1], loop[1:])])


def hits(edge, x, y, th):
    c, s = math.cos(th), math.sin(th)
    i = ((y + s * edge[:, 0] + c * edge[:, 1] - dwb.ORG[1]) / dwb.RES).astype(int).clip(0, dwb.H - 1)
    j = ((x + c * edge[:, 0] - s * edge[:, 1] - dwb.ORG[0]) / dwb.RES).astype(int).clip(0, dwb.W - 1)
    return occ[i, j].any()


def drive(robot, start, goal, offset=(0., 0.), T=150., vmax=.2, turn=.4, slew=.5, vmin=.1, look=.6):
    edge, tol = robot['edge'], .07
    x, y, th = start
    v = w = t = 0.
    stopped = 0.; least = 9.; latched = False; blocked = 0; still = 0.
    while t < T:
        ex, ey = x + offset[0], y + offset[1]           # what AMCL would report
        if abs(t - round(t)) < 1e-6:
            path = dwb.plan((ex, ey), goal[:2])
        away = math.hypot(ex - goal[0], ey - goal[1])
        latched = away < (.15 if latched else tol)
        turning = math.remainder(goal[2] - th, 2 * math.pi)
        if latched and abs(turning) < .05:
            # Nav2 stops commanding here; the drive still ramps down.
            past = math.remainder(th + math.copysign(w * w / (2 * slew), w) - goal[2], 2 * math.pi)
            return dict(ok=True, t=round(t), least=round(least, 3), blocked=blocked, heading=round(math.degrees(past), 1))
        i0 = int(np.argmin(np.hypot(*(path - [ex, ey]).T)))
        rest = path[i0:]
        far = np.hypot(*(rest - [ex, ey]).T)
        k = np.nonzero(far >= look)[0]
        carrot = rest[-1] if not len(k) else rest[k[0]]
        if len(k) and k[0] > 0:                          # interpolated on the lookahead circle
            a, b = rest[k[0] - 1], rest[k[0]]
            lo, hi = 0., 1.
            for _ in range(20):
                m = .5 * (lo + hi); q = a + m * (b - a)
                lo, hi = (m, hi) if math.hypot(*(q - [ex, ey])) < look else (lo, m)
            carrot = a + hi * (b - a)
        dx, dy = carrot - [ex, ey]
        cx, cy = math.cos(th) * dx + math.sin(th) * dy, -math.sin(th) * dx + math.cos(th) * dy
        reach = math.hypot(cx, cy)
        curve = 2 * cy / reach ** 2 if reach > 1e-3 else 0.
        angle = math.atan2(cy, cx)
        if latched or abs(angle) > .785:
            cv, cw = 0., math.copysign(turn, turning if latched else angle)
        else:
            cv = vmax
            if abs(curve) > 1 / .9:
                cv *= 1 / (abs(curve) * .9)
            cv = max(cv, vmin)
            left = np.hypot(*np.diff(rest, axis=0).T).sum() if len(rest) > 1 else away
            if left < 1.:
                cv = min(cv, max(.04, vmax * left))
            cw = max(-.5, min(.5, cv * curve))
        # projected arc of at most 1 s, no farther than the carrot
        hit = hits(edge, ex, ey, th); px, py, pt = ex, ey, th
        n = 1
        step = dwb.RES / max(abs(cv), 1e-9) if cv > 0 else .5
        while not hit and n * step < 1.0:
            px += step * cv * math.cos(pt); py += step * cv * math.sin(pt); pt += step * cw; n += 1
            if math.hypot(px - ex, py - ey) > reach:
                break
            hit = hits(edge, px, py, pt)
        if hit:
            cv = cw = 0.; blocked += 1; stopped += .05
            if stopped > 5.:
                return dict(ok=False, why='collision ahead at (%.2f, %.2f, %.2f)' % (x, y, th), least=round(least, 3))
        else:
            stopped = 0.
        v += np.clip(cv - v, -.05 * .2, .05 * .2); w += np.clip(cw - w, -.05 * slew, .05 * slew)
        still += .05 * (abs(v) < .005 and abs(w) < .01)
        x += v * math.cos(th) * .05; y += v * math.sin(th) * .05; th += w * .05
        c, s = math.cos(th), math.sin(th)
        px, py = x + c * edge[:, 0] - s * edge[:, 1], y + s * edge[:, 0] + c * edge[:, 1]
        least = min(least, float(dist[((py - dwb.ORG[1]) / dwb.RES).astype(int).clip(0, dwb.H - 1), ((px - dwb.ORG[0]) / dwb.RES).astype(int).clip(0, dwb.W - 1)].min()))
        t = round(t + .05, 3)
    return dict(ok=False, why='time out at (%.2f, %.2f, %.2f)' % (x, y, th), least=round(least, 3), still=round(still, 1))


# TIAGo's hull: the 0.30 m base circle and the block carried 0.62 m ahead.
stretch = dict(edge=outline(circle(.34)), radius=.34, slew=.5)
tiago = dict(edge=outline(circle(.33)), radius=.33, slew=.4)
front = [(.72, -.10), (.72, .10)]
arc = [p for p in circle(.33) if p[0] < .30]
arc.sort(key=lambda p: math.atan2(p[1], p[0]) % (2 * math.pi))
loaded = dict(edge=outline(arc + front), radius=.33, slew=.4)
LEGS = {'stretch carry': (stretch, (.95, -.98, 1.571), (1.029, 3.95, 3.142)),
        'tiago carry': (loaded, (.23, 0., 0.), (.45, 3.23, 1.571))}

if __name__ == '__main__':
    offsets = [(0., 0.), (-.04, -.05), (.05, 0.), (-.05, 0.), (0., .05), (0., -.08)]
    for name, (robot, start, goal) in LEGS.items():
        for inflation, turn in ((.55, .4), (.75, .4), (.75, .3), (.75, .2)):
            costmap(robot['radius'], inflation)
            rows = [drive(robot, start, goal, o, slew=robot['slew'], turn=turn) for o in offsets]
            good = [r for r in rows if r['ok']]
            print('%s: inflation %.2f m, turning %.1f rad/s: %d of %d arrive, least room %.2f m, %s s, heading error %s deg' % (
                name, inflation, turn, len(good), len(rows), min(r['least'] for r in rows), max((r['t'] for r in good), default=None),
                max((abs(r['heading']) for r in good), default=None)), *[r['why'] for r in rows if not r['ok']], flush=True)
