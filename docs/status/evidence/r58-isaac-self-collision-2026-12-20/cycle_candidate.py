#!/usr/bin/env python3
"""The December 17 bench cycle (../r58-leap-urdf-2026-12-17/hand_cycle.py, unchanged) with a candidate grasp in place
of leap_bench.GRASP_STAGES (2026-12-20): the bench module is copied, its GRASP_STAGES, GRASP_SECONDS and GRASP
replaced, and hand_cycle.py runs on the copy.
usage: cycle_candidate.py '{"stages": [...], "seconds": [...]}'
       cycle_candidate.py --simulator <isaac|pybullet>    the bench's declared grasp there (leap_bench.grasp_stages)"""
import json, os, runpy, sys, types
from robot_lab_utils import leap_bench
if sys.argv[1] == '--simulator':
    candidate = dict(stages=leap_bench.grasp_stages(sys.argv[2]), seconds=leap_bench.GRASP_SECONDS)
else:
    candidate = json.loads(sys.argv[1])
module = types.ModuleType('robot_lab_utils.leap_candidate')
module.__dict__.update({k: v for k, v in vars(leap_bench).items() if not k.startswith('__')})
module.GRASP_STAGES = tuple(candidate['stages'])
module.GRASP_SECONDS = tuple(candidate.get('seconds', leap_bench.GRASP_SECONDS))
module.GRASP = {name: value for stage in module.GRASP_STAGES for name, value in stage.items()}
sys.modules[module.__name__] = module
sys.argv = [sys.argv[0], 'leap_candidate']
runpy.run_path(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'r58-leap-urdf-2026-12-17', 'hand_cycle.py'),
               run_name='__main__')
