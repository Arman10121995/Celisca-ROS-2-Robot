#!/usr/bin/env python3
"""ROS-free command tracking of the Cassie profile, from its home pose."""
import math
import sys

import mujoco
import numpy as np
import yaml

sys.path.insert(0, '/workspace/molar/ros_ws/bumperbot_ws/src/robot_lab_mujoco/python')
from robot_lab_mujoco.cassie_policy import NativeCassiePolicy, heading_of  # noqa: E402

COMMANDS = dict(stand=(0, 0), slow=(.12, 0), quarter=(.25, 0), half=(.5, 0), full=(1, 0), reverse=(-.25, 0),
                turn_l=(0, .4), turn_r=(0, -.4), arc_l=(.5, .4), arc_r=(.5, -.4))
SETTLE, MEASURE, END = 2., 7., 12.

profiles = yaml.safe_load(open(sys.argv[1]+'/installed/robots.yaml'))['robots']
for robot in sys.argv[2:]:
    profile = profiles[robot]
    for name, (forward, turn) in COMMANDS.items():
        spec = mujoco.MjSpec.from_file(profile['native_mjcf'])
        spec.worldbody.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0, 0, .05],
                                friction=[1, .005, .0001], contype=1, conaffinity=1,
                                condim=3)  # the model's default of 1 would leave the floor without friction
        model = spec.compile()
        data = mujoco.MjData(model)
        controller = NativeCassiePolicy(model, data, profile['locomotion_policy_config'], profile['native_mjcf'])
        mujoco.mj_resetDataKeyframe(model, data, 0)
        mujoco.mj_forward(model, data)
        motion, height = [], []
        every = max(1, round(.02/model.opt.timestep))
        for step in range(round(END/model.opt.timestep)):
            if step % every == 0:
                controller.receive(*((forward, 0, turn) if data.time >= SETTLE else (0, 0, 0)))
            controller.before_step()
            mujoco.mj_step(model, data)
            controller.after_step()
            if controller.fault:
                break
            if data.time > MEASURE:
                yaw, v = heading_of(data.qpos[3:7]), data.qvel
                motion.append([math.cos(yaw)*v[0]+math.sin(yaw)*v[1], -math.sin(yaw)*v[0]+math.cos(yaw)*v[1], v[5]])
                height.append(data.qpos[2])
        print('%-26s %-8s %-10s mean %s h %s %s t=%.1f' % (
            robot, name, (forward, turn), np.mean(motion, 0).round(3) if motion else None,
            (round(min(height), 3), round(max(height), 3)) if height else None, controller.fault, data.time), flush=True)
