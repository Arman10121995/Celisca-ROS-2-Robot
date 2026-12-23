#!/usr/bin/env python3
"""Held turns at the fork's own evaluation command (0.5 rad/s), through scripts/bhl_policy_screen.py."""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[4] / 'scripts'))
import bhl_policy_screen  # noqa: E402

bhl_policy_screen.CASES = {'turn_pos_05': (0.0, 0.5), 'turn_neg_05': (0.0, -0.5), 'arc_pos': (0.25, 0.5)}

if __name__ == '__main__':
    bhl_policy_screen.main()
