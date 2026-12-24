#!/usr/bin/env python3
"""Print the README table from results/*.json."""
import json
from pathlib import Path

for path in sorted((Path(__file__).parent / 'results').glob('*.json')):
    run = json.loads(path.read_text())
    result = run.get('result') or {}
    legs = [s for s in result.get('stages') or [] if 'localization_error_m' in s]
    print(path.stem, 'passed' if run.get('passed') else 'FAILED', run.get('final_message'),
          'withdrawn', run.get('withdrawal_verified'), 'loaded leg', run.get('loaded_nav2_outcome'))
    print('  seconds', result.get('seconds'), 'estimate error m',
          (result.get('perceived') or {}).get('error_m'))
    for leg in legs:
        print('  ', leg.get('phase'), 'handed_over', leg.get('handed_over'),
              'AMCL m', leg['localization_error_m'], 'rad', leg.get('localization_yaw_error_rad'),
              'goal m', leg.get('goal_error_m'))
    for stage in result.get('stages') or []:
        if 'place' in str(stage.get('stage')) or 'plan_error' in str(stage):
            print('  ', {k: v for k, v in stage.items() if not isinstance(v, (dict, list))})
