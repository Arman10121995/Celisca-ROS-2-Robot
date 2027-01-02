#!/usr/bin/env python3
"""Median speed of the four robots up / across / down, per policy, from uphill.py's reports.

    table.py REPORT.json... [--case "field 2 ms mpr"] [--delay 4]
"""
import argparse, json, statistics
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
parser.add_argument('reports', nargs='+'); parser.add_argument('--case', default='field 2 ms mpr'); parser.add_argument('--delay', type=float, default=4)
args = parser.parse_args()
middle = lambda v: f'{statistics.median(0.0 if x is None else x for x in v):.2f}'
for report in args.reports:
    rows = [r for r in json.load(open(report))['rows'] if r['case'] == args.case and r['delay_ms'] == args.delay]
    for command in sorted({r['command'] for r in rows}):
        print(f"| {Path(report).stem} | {command} | " + ' | '.join(
            ' / '.join(middle(r[d]) for d in ('up', 'across', 'down')) + (f" ({r['falls']} fell)" if r['falls'] else '')
            for r in sorted(rows, key=lambda r: r['slope_deg']) if r['command'] == command) + ' |')
