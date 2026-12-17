#!/usr/bin/env python3
"""Install the pinned dex-urdf Wonik Allegro right hand on a lab bench lift for the URDF backends (R5.8).

Same as `provision_hand_bench.py allegro`; kept for the documented command (the shared provisioner reproduces the
2026-12-10 install byte for byte, 2026-12-17).
"""
from provision_hand_bench import main

if __name__ == '__main__':
    main(hand='allegro')
