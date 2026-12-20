"""Convert Harmonic SceneBroadcaster frames to the fetch tool pose contract."""
import math
import time

from scipy.spatial.transform import Rotation


class ToolPose:
    """Consume each measured pose once, paired to the current workcell clock."""

    def __init__(self, model, tool):
        self.model, self.tool = model, tool
        self.clear()

    def clear(self):
        self.sample = None
        self.sent = None

    def receive(self, message):
        # The model is in world coordinates. Link poses in this same
        # snapshot are model-relative, including on a tilted chassis.
        frames = {}
        for frame in message.pose:
            if frame.name not in (self.model, self.tool):
                continue
            p, q = frame.position, frame.orientation
            xyz, quat = (p.x, p.y, p.z), (q.x, q.y, q.z, q.w)
            if (frame.name in frames or not all(map(math.isfinite, xyz))
                    or not .99 <= math.hypot(*quat) <= 1.01):
                self.sample = None
                return
            frames[frame.name] = xyz, Rotation.from_quat(quat)
        if len(frames) != 2:
            self.sample = None
            return
        base, orientation = frames[self.model]
        offset, local = frames[self.tool]
        xyz = orientation.apply(offset) + base
        x, y, z, w = (orientation * local).as_quat()
        stamp = message.header.stamp
        self.sample = (time.monotonic(), stamp.sec + stamp.nsec * 1e-9,
                       {self.tool: [*xyz.tolist(), w, x, y, z]})

    def take(self, now, sim):
        sample = self.sample
        if sample is None:
            return None
        received, stamp, pose = sample
        if (now - received >= .35 or abs(sim - stamp) >= .12
                or (self.sent is not None and stamp <= self.sent)):
            return None
        self.sent = stamp
        return pose
