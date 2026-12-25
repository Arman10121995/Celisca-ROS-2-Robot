"""Print outcome, carry drift, base tilt and release place of every recorded fetch."""
import json
import pathlib

for path in sorted((pathlib.Path(__file__).parent / 'results').glob('*/*/*.json')):
    if path.stem.endswith('-receipt'):
        continue
    report = json.loads(path.read_text() or '{}')
    receipt_path = path.with_name(path.stem + '-receipt.json')
    receipt = json.loads(receipt_path.read_text()) if receipt_path.exists() else {}
    phases = {s['phase']: s for s in receipt.get('stages', []) if 'phase' in s}
    tilt = [s['base_tilt_deg'] for s in receipt.get('trace', []) if s.get('base_tilt_deg') is not None]
    place = (receipt.get('plan') or {}).get('place_xy')
    final = phases.get('clear_arrived', {}).get('object_final_pose')
    error = None if not (place and final) else round(1000 * ((final[0] - place[0])**2 + (final[1] - place[1])**2)**.5, 1)
    print('/'.join(path.parts[-3:]), 'passed' if report.get('passed') else 'FAILED',
          'carry_s=%s' % phases.get('carry', {}).get('seconds'),
          'drift_mm=%s' % (None if 'carry_arrived' not in phases else round(1000 * phases['carry_arrived']['max_carry_drift_m'], 1)),
          'max_tilt_deg=%s' % (max(tilt) if tilt else None), 'place_error_mm=%s' % error,
          repr((report.get('result') or {}).get('message') or report.get('error')))
