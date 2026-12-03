#!/usr/bin/env python3
"""Prepare the installed F100 mobile model from a Robot Lab checkout."""
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/robot_lab_adapter'))
from robot_lab_adapter.prepare_f100_harmonic import main


if __name__ == '__main__':
    main()
