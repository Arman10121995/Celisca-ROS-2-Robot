#!/usr/bin/env python3
"""Turn and drive TIAGo in Isaac under several settings and compare wheel speed with base motion.

usage: tiago_isaac_turn.py CFG.json OUT_DIR [--only NAME ...]

CFG.json is the configuration the real spawner sent (recorded with ../r36-eve-2026-12-26/record_cfg.sh). Each variant
starts the unchanged isaac_runtime.py without cameras or lidar, arm at its spawn posture, and commands the wheels
directly. Per step: the commanded base rate, the rate the measured wheel speeds stand for, and the base's own rate.
Wheels below the command mean the drive falls short; a base below its wheels means they slip. Diagnosis only."""
import argparse, json, math, os, signal, subprocess, sys, tempfile, threading
HERE = os.path.dirname(os.path.abspath(__file__))
REPLAY = os.path.join(HERE, '../r36-eve-2026-12-26/isaac_stability.py')    # its --inside mode runs the runtime
STEPS = [(kind, value) for kind, values in (('turn', (.05, .1, .2, .4, -.1, -.4)), ('drive', (.03, .1, .2))) for value in values]
MOVE, REST, START = 4., 1.5, 2.

WHEELS = ('wheel_left_joint', 'wheel_right_joint')
LOSSES = {name: dict(friction=0., damping=0., max_velocity=100.) for name in WHEELS}
VARIANTS = {   # changes to the recorded configuration; 'urdf' holds text replacements in the description
    'baseline': {},
    'no_wheel_losses': dict(source_wheel_losses=LOSSES),
    'effort_60': dict(urdf=[('<limit effort="6.0" velocity="100.0"/>', '<limit effort="60.0" velocity="100.0"/>')]),
    'narrow_tyre': dict(urdf=[('<cylinder length="0.04" radius="0.0985"/>', '<cylinder length="0.008" radius="0.0985"/>')]),
    'iterations_64_16': dict(probe_iterations=[64, 16]),
    'physics_240hz': dict(physics_rate=240.),
    'no_source_friction': dict(source_link_friction={}),
}


def schedule(t, sep, radius):
    """(step index or None, left wheel rate, right wheel rate) at simulated time t."""
    index, inside = divmod(t - START, MOVE + REST)
    if t < START or index >= len(STEPS) or inside > MOVE:
        return None, 0., 0.
    kind, value = STEPS[int(index)]
    v, w = (value, 0.) if kind == 'drive' else (0., value)
    return int(index), (v - w * sep / 2) / radius, (v + w * sep / 2) / radius


def run(name, change, base, out):
    from robot_lab_utils.isaac_env import find_isaac_python, isaac_preload_libraries
    change = dict(change); cfg = json.loads(json.dumps(base))
    for old, new in change.pop('urdf', ()):
        text = open(cfg['urdf_file']).read()
        if old not in text:
            raise SystemExit(f'{name}: {old} is not in the description')
        cfg['urdf_file'] = os.path.join(out, name + '.urdf'); open(cfg['urdf_file'], 'w').write(text.replace(old, new))
    cfg.update(change)
    for sensor in ('camera', 'wrist_camera', 'scan'):
        if cfg.get(sensor): cfg[sensor]['rate'] = 0.
    sep, radius = cfg['wheel_separation'], cfg['wheel_radius']
    home = dict(cfg['articulation_spawn_positions'])
    fifo = tempfile.mktemp(prefix='isaac_evt_', dir=out); os.mkfifo(fifo)
    python = find_isaac_python()
    env = dict(os.environ, ISAAC_EVENT_FIFO=fifo, ACCEPT_EULA='YES', OMNI_KIT_ACCEPT_EULA='YES',
               LD_PRELOAD=isaac_preload_libraries(python, os.environ.get('LD_PRELOAD', '')))
    log = open(os.path.join(out, name + '.log'), 'w')
    process = subprocess.Popen([python, '-u', REPLAY, '--inside'], stdin=subprocess.PIPE, stdout=log,
                               stderr=subprocess.STDOUT, text=True, bufsize=1, env=env, start_new_session=True)
    process.stdin.write(json.dumps(cfg) + '\n'); process.stdin.flush()
    now, done = [0.], threading.Event()
    def feed():
        while not done.wait(.03):
            _, left, right = schedule(now[0], sep, radius)
            targets = dict(position=home, velocity=dict(zip(WHEELS, (left, right))), effort={})
            try: process.stdin.write(json.dumps(dict(joint_targets=targets)) + '\n'); process.stdin.flush()
            except (BrokenPipeError, ValueError): return
    timer = threading.Timer(420, lambda: os.killpg(process.pid, signal.SIGKILL)); timer.daemon = True; timer.start()
    rows, dofs, error = [], [], None
    with os.fdopen(os.open(fifo, os.O_RDWR), 'r') as events:
        threading.Thread(target=lambda: (process.wait(), open(fifo, 'w').write('{"event": "exit"}\n')), daemon=True).start()
        for text in events:
            try: event = json.loads(text)
            except ValueError: continue
            kind = event.get('event')
            if kind == 'ready':
                dofs = event.get('dofs') or []; threading.Thread(target=feed, daemon=True).start()
            elif kind == 'log': log.write(event['msg'] + '\n')
            elif kind == 'error': error = event.get('message'); break
            elif kind == 'exit': error = error or 'runtime ended'; break
            elif kind == 'state':
                rows.append(event); now[0] = event['t']
                if event['t'] >= START + len(STEPS) * (MOVE + REST): break
    done.set(); timer.cancel()
    try: process.stdin.write('{"cmd": "shutdown"}\n'); process.stdin.close()
    except (BrokenPipeError, ValueError): pass
    try: process.wait(40)
    except subprocess.TimeoutExpired: os.killpg(process.pid, signal.SIGKILL)
    if os.path.exists(fifo): os.unlink(fifo)
    log.close()
    def yaw(q): return math.atan2(2 * (q[3]*q[2] + q[0]*q[1]), 1 - 2 * (q[1]**2 + q[2]**2))
    result = []
    for index, (kind, value) in enumerate(STEPS):
        begin = START + index * (MOVE + REST)
        late = [r for r in rows if begin + MOVE - 1.5 < r['t'] < begin + MOVE - .1 and r.get('jvel')]
        if len(late) < 3: continue
        left, right = (sum(r['jvel'][dofs.index(w)] for r in late) / len(late) * radius for w in WHEELS)
        span = late[-1]['t'] - late[0]['t']; heading = yaw(late[0]['orn'])
        dx, dy = (late[-1]['pos'][i] - late[0]['pos'][i] for i in (0, 1))
        moved = math.remainder(yaw(late[-1]['orn']) - heading, 2 * math.pi) / span if kind == 'turn' else \
            (dx * math.cos(heading) + dy * math.sin(heading)) / span
        wheels = (right - left) / sep if kind == 'turn' else (left + right) / 2
        result.append(dict(step=kind, command=value, wheels=round(wheels, 4), base=round(moved, 4)))
    return dict(variant=name, error=error, samples=len(rows), steps=result)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cfg'); parser.add_argument('out'); parser.add_argument('--only', nargs='*')
    args = parser.parse_args(); os.makedirs(args.out, exist_ok=True)
    base = json.load(open(args.cfg))
    with open(os.path.join(args.out, 'turns.jsonl'), 'a') as sink:
        for name in args.only or VARIANTS:
            row = run(name, VARIANTS[name], base, args.out)
            sink.write(json.dumps(row) + '\n'); sink.flush()
            print(name, row['error'] or '', f"{row['samples']} samples", flush=True)
            for s in row['steps']:
                print(f"   {s['step']:5} {s['command']:+.2f}  wheels {s['wheels']:+.3f}  base {s['base']:+.3f}", flush=True)
