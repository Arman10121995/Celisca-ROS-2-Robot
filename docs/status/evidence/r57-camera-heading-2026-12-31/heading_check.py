"""Heading error of the RGB-D fit on 400 drawn cube tops, as the arm lab's overhead camera sees them.

Usage: heading_check.py TEST_FILE, with the test file from heading.patch. PYTHONPATH selects the estimator.
"""
import math
import runpy
import sys

import numpy as np

from robot_lab_utils import rgbd_boxes

test = runpy.run_path(sys.argv[1])
config = test['configuration']()
config['boxes'][0]['size_m'] = [.04] * 3
binding = rgbd_boxes.bindings(config)['cube']
rng = np.random.default_rng(3)
errors = []
for _ in range(400):
    yaw, centre = rng.uniform(-math.pi / 4, math.pi / 4), rng.uniform(-.1, .1, 2)
    rgb, depth, k, world = test['overhead_cube'](yaw, centre)
    w, _, _, z = rgbd_boxes.estimate_box(rgb, depth, k, [], world, binding)['orientation_wxyz']
    errors.append(abs((2 * math.atan2(z, w) - yaw + math.pi / 4) % (math.pi / 2) - math.pi / 4))
errors = np.degrees(errors)
print(f'{rgbd_boxes.__file__}: mean {errors.mean():.2f} p95 {np.percentile(errors, 95):.2f} max {errors.max():.2f} deg')
