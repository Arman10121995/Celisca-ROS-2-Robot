#!/usr/bin/env python3
"""The walking policies on Bullet with two forms of the PD law. Offline, no ROS.

    law_probe.py OUT.json LAW RATE SLOPES POLICY_DIR...

LAW: softened  torque / (1 + x), the law until 2027-01-02
     exact     torque / max(1, x)
with x = dt (kd + dt kp) / I. Runs walk_probe.py's commands; a negative slope is walked downhill.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'r12-pybullet-walking-2027-01-01'))
import numpy as np
import walk_probe as w


class Plant(w.JointPDPlant):
    law = 'softened'

    def step(self, now):
        command, dt = self.command, self.dt
        target = command.command(now)
        stale = command.stale(now) and command.stale_mode != 'hold'
        kp, kd = (command.kp, command.kd) if stale else command.gains
        kp = np.where(self.position, kp, 0.)
        q, dq = np.array([s[:2] for s in self.p.getJointStates(self.robot, self.indices)]).T
        torque = kp*(target-q-dt*dq)+kd*(np.where(self.position, 0., target)-dq)
        x = dt*(kd+dt*kp)/self.inertia
        torque = np.clip(torque/(1+x if self.law == 'softened' else np.maximum(1., x)), -command.limits, command.limits)
        self.p.setJointMotorControlArray(self.robot, self.indices, self.p.TORQUE_CONTROL, forces=torque.tolist())
        return torque


if __name__ == '__main__':
    out, Plant.law, rate, slopes, *policies = sys.argv[1:]
    assert Plant.law in ('softened', 'exact')
    w.JointPDPlant = Plant
    source = Path(w.__file__).read_text().split("if __name__ == '__main__':")[1]
    sys.argv = ['walk_probe.py', out, *policies, '--rates', rate, '--slopes='+slopes]
    exec(compile('if True:'+source, w.__file__, 'exec'), vars(w))
