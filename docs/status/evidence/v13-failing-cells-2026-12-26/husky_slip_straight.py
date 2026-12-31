#!/usr/bin/env python3
"""Straight driving only, before any turn: the baseline the first Husky slip round could not give."""
import husky_slip_probe

husky_slip_probe.PHASES = [('straight', .4, 0., 6.), ('reverse', -.3, 0., 6.), ('stop', 0., 0., 3.)]

if __name__ == '__main__':
    raise SystemExit(husky_slip_probe.main())
