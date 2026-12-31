"""Fastest walk and in-place turn each multi-leg gait can execute: the longest foot stride is capped at max_stride."""
import math
from pathlib import Path

import numpy as np
import yaml
from robot_lab_utils.gait_model import GaitModel

robots = Path(__file__).resolve().parents[4]/'src/robot_lab_robots'
for robot in ('hexapod_ros2', 'lab_octopod', 'lab_centipede'):
    config = yaml.safe_load((robots/robot/'config/gait.yaml').read_text())
    model = GaitModel((robots/config['description']).read_text(), config)
    reach = []
    for leg in model.legs:
        origin, heading = model.root_pose(leg['root'], {})
        x, y = model.home[leg['id']][:2]
        reach.append(np.linalg.norm(origin+[math.cos(heading)*x-math.sin(heading)*y, math.sin(heading)*x+math.cos(heading)*y]))
    speed = config['max_stride']/(config['cycle_s']*model.offset(model.legs[0], config['default_gait'])[1])
    print(f'{robot}: farthest foot {max(reach):.3f} m, walk {speed:.4f} m/s, turn {speed/max(reach):.4f} rad/s, max_yaw {config["max_yaw"]}')
