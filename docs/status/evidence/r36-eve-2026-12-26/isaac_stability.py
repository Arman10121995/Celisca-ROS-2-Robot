#!/usr/bin/env python3
"""Hold EVE R3 at home in Isaac under several runtime settings and report how far it moves by itself.

usage: isaac_stability.py CFG.json OUT_DIR [--seconds 10] [--only NAME ...]

CFG.json is the configuration the real spawner sent (record it with ISAAC_PYTHON=<record_cfg.sh>). Each variant starts
isaac_runtime.py from the source tree with that configuration, no cameras, wheels at zero speed and the joints at their
spawn posture. One line per variant: largest tilt, height range, yaw and displacement, worst joint error."""
import argparse, json, math, os, signal, subprocess, sys, tempfile, threading, time
REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), '../../../..'))
RUNTIME = os.path.join(REPO, 'src/robot_lab_isaac/python/robot_lab_isaac')

VARIANTS = {   # changes to the recorded configuration; 'probe_iterations' is applied by inside() below
    'baseline': {},
    'baseline_repeat': {},
    'no_native_gravity': dict(articulation_native_gravity=False),
    'armature_arms': dict(articulation_armature='arms'),
    'iterations_32_8': dict(probe_iterations=[32, 8]),
    'armature_iterations': dict(articulation_armature='arms', probe_iterations=[32, 8]),
    'no_gravity_iterations': dict(articulation_native_gravity=False, probe_iterations=[32, 8]),
    'physics_240hz': dict(physics_rate=240.),
    'physics_120hz': dict(physics_rate=120.),
    'physics_120hz_iterations': dict(physics_rate=120., probe_iterations=[32, 8]),
    'physics_240hz_iterations': dict(physics_rate=240., probe_iterations=[32, 8]),
    'no_source_friction': dict(source_link_friction={}),
}


def inside():
    """In Isaac's Python: the unchanged runtime, with the solver iterations of a variant."""
    sys.path.insert(0, RUNTIME)
    line = sys.stdin.readline()
    wanted = json.loads(line).get('probe_iterations')
    source = open(os.path.join(RUNTIME, 'isaac_runtime.py')).read()

    class Replay:   # hand the configuration line back to the runtime
        def __init__(self): self.first = line
        def readline(self):
            first, self.first = self.first, None
            return first if first is not None else sys.__stdin__.readline()
        def __iter__(self): return iter(self.readline, '')
        def __getattr__(self, name): return getattr(sys.__stdin__, name)
    sys.stdin = Replay()
    scope = dict(__name__='isaac_runtime', __file__=os.path.join(RUNTIME, 'isaac_runtime.py'))
    head, main = source.split('\nif __name__ == "__main__":', 1)
    exec(compile(head, scope['__file__'], 'exec'), scope)
    if wanted:
        author = scope['_author_articulation_drives']
        def with_iterations(stage, *args, **kwargs):
            from pxr import UsdPhysics
            for prim in stage.Traverse():
                if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
                    print('iterations', prim.GetPath(), scope['_set_solver_iterations'](prim, *wanted), flush=True)
            return author(stage, *args, **kwargs)
        scope['_author_articulation_drives'] = with_iterations
    scope['__name__'] = '__main__'
    exec(compile('if True:' + main, scope['__file__'], 'exec'), scope)


def run(name, change, cfg, out, seconds):
    from robot_lab_utils.isaac_env import find_isaac_python, isaac_preload_libraries
    cfg = {**json.loads(json.dumps(cfg)), **change}
    for camera in ('camera', 'wrist_camera'):
        if cfg.get(camera):
            cfg[camera]['rate'] = 0.
    if cfg.get('articulation_armature') == 'arms':
        cfg['articulation_armature'] = {j: .01 for j in cfg['articulation_joints'] if any(
            part in j for part in ('shoulder', 'elbow', 'wrist', 'neck'))}
    home = dict(cfg['articulation_spawn_positions'])
    targets = dict(joint_targets=dict(position=home, velocity={j: 0. for j in cfg['drive_wheel_joints']}, effort={}))
    fifo = tempfile.mktemp(prefix='isaac_evt_', dir=out); os.mkfifo(fifo)
    python = find_isaac_python()
    env = dict(os.environ, ISAAC_EVENT_FIFO=fifo, ACCEPT_EULA='YES', OMNI_KIT_ACCEPT_EULA='YES',
               LD_PRELOAD=isaac_preload_libraries(python, os.environ.get('LD_PRELOAD', '')))
    log = open(os.path.join(out, name + '.log'), 'w')
    process = subprocess.Popen([python, '-u', os.path.abspath(__file__), '--inside'], stdin=subprocess.PIPE, stdout=log,
                               stderr=subprocess.STDOUT, text=True, bufsize=1, env=env, start_new_session=True)
    process.stdin.write(json.dumps(cfg) + '\n'); process.stdin.flush()
    done = threading.Event()
    def feed():
        while not done.wait(.05):
            try: process.stdin.write(json.dumps(targets) + '\n'); process.stdin.flush()
            except (BrokenPipeError, ValueError): return
    timer = threading.Timer(300, lambda: os.killpg(process.pid, signal.SIGKILL)); timer.daemon = True; timer.start()
    rows, dofs, error = [], [], None
    # Read and write: the open does not block when the runtime dies before it opens its end.
    with os.fdopen(os.open(fifo, os.O_RDWR), 'r') as events:
        # A silent runtime is ended by the timer; this write then releases the blocked read.
        threading.Thread(target=lambda: (process.wait(), open(fifo, 'w').write('{"event": "exit"}\n')), daemon=True).start()
        for text in events:
            try: event = json.loads(text)
            except ValueError: continue
            kind = event.get('event')
            if kind == 'ready':
                dofs = event.get('dofs') or []
                threading.Thread(target=feed, daemon=True).start()
            elif kind == 'log': log.write(event['msg'] + '\n')
            elif kind == 'error': error = event.get('message'); break
            elif kind == 'exit': error = error or 'runtime ended'; break
            elif kind == 'state':
                rows.append(event)
                if event['t'] >= seconds: break
    done.set(); timer.cancel()
    try: process.stdin.write('{"cmd": "shutdown"}\n'); process.stdin.close()
    except (BrokenPipeError, ValueError): pass
    try: process.wait(40)
    except subprocess.TimeoutExpired: os.killpg(process.pid, signal.SIGKILL)
    os.unlink(fifo); log.close()
    result = dict(variant=name, error=error, samples=len(rows))
    if rows:
        def tilt(q): return math.acos(max(-1., min(1., 1 - 2 * (q[0]**2 + q[1]**2))))
        def yaw(q): return math.atan2(2 * (q[3]*q[2] + q[0]*q[1]), 1 - 2 * (q[1]**2 + q[2]**2))
        first = rows[0]['pos']; turned, last = [0.], yaw(rows[0]['orn'])
        for row in rows[1:]:
            now = yaw(row['orn']); turned.append(turned[-1] + math.remainder(now - last, 2 * math.pi)); last = now
        joints = [(abs(row['jpos'][dofs.index(j)] - value), j, row['t'])
                  for row in rows if row.get('jpos') for j, value in home.items() if j in dofs]
        worst = max(joints, default=(0, '', 0))
        result.update(seconds=round(rows[-1]['t'], 2), max_tilt_rad=round(max(tilt(r['orn']) for r in rows), 4),
            z_range_m=[round(f(r['pos'][2] for r in rows), 4) for f in (min, max)],
            max_yaw_rad=round(max(map(abs, turned)), 4),
            max_displacement_m=round(max(math.dist(r['pos'][:2], first[:2]) for r in rows), 4),
            worst_joint=[worst[1], round(worst[0], 4), round(worst[2], 2)],
            late_max_speed=round(max((max(map(abs, r['jvel'])) for r in rows if r.get('jvel') and r['t'] > seconds / 2), default=0), 4))
        # First second in full: which joint moves first tells the cause.
        json.dump([dict(t=r['t'], pos=r['pos'], orn=r['orn'], jpos=dict(zip(dofs, r.get('jpos') or []))) for r in rows if r['t'] < 1.5],
                  open(os.path.join(out, name + '.first.json'), 'w'))
    return result


if __name__ == '__main__':
    if sys.argv[1:] == ['--inside']:
        inside(); sys.exit()
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cfg'); parser.add_argument('out')
    parser.add_argument('--seconds', type=float, default=10.); parser.add_argument('--only', nargs='*')
    args = parser.parse_args(); os.makedirs(args.out, exist_ok=True)
    base = json.load(open(args.cfg))
    with open(os.path.join(args.out, 'stability.jsonl'), 'a') as sink:
        for name in args.only or VARIANTS:
            row = json.dumps(run(name, VARIANTS[name], base, args.out, args.seconds))
            print(row, flush=True); sink.write(row + '\n'); sink.flush()
