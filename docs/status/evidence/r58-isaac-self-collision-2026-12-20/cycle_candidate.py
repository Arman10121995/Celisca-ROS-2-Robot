#!/usr/bin/env python3
"""The December 17 bench cycle (../r58-leap-urdf-2026-12-17/hand_cycle.py, unchanged) with a candidate grasp in place
of the bench module's GRASP_STAGES (2026-12-20): the module is copied, its GRASP_STAGES, GRASP_SECONDS and GRASP
replaced, and hand_cycle.py runs on the copy.
usage: cycle_candidate.py [--module leap_bench|allegro_bench] '{"stages": [...], "seconds": [...]}'
       cycle_candidate.py [--module ...] --simulator <isaac|pybullet>   the bench's declared grasp there (grasp_stages)
The module defaults to leap_bench."""
import importlib, json, os, runpy, sys, types
args, bench_name = sys.argv[1:], 'leap_bench'
if args[:1] == ['--module']:
    bench_name, args = args[1], args[2:]
bench = importlib.import_module('robot_lab_utils.'+bench_name)
if args[0] == '--simulator':
    candidate = dict(stages=bench.grasp_stages(args[1]), seconds=getattr(bench, 'GRASP_SECONDS', None))
else:
    candidate = json.loads(args[0])
module = types.ModuleType('robot_lab_utils.bench_candidate')
module.__dict__.update({k: v for k, v in vars(bench).items() if not k.startswith('__')})
module.GRASP_STAGES = tuple(candidate['stages'])
if candidate.get('seconds') or hasattr(bench, 'GRASP_SECONDS'):
    module.GRASP_SECONDS = tuple(candidate.get('seconds') or bench.GRASP_SECONDS)
module.GRASP = {name: value for stage in module.GRASP_STAGES for name, value in stage.items()}
sys.modules[module.__name__] = module
sys.argv = [sys.argv[0], 'bench_candidate']
runpy.run_path(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'r58-leap-urdf-2026-12-17', 'hand_cycle.py'),
               run_name='__main__')
