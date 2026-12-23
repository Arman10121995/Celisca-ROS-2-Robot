"""Frame conventions of the PyBullet, MuJoCo and Isaac Sim bridges.

Each test pins a defect that made localization, mapping or navigation wrong
on a non-Gazebo backend:

* MuJoCo published ``xquat`` (w, x, y, z) as ROS (x, y, z, w), so a level
  robot was reported rolled 180 degrees.
* All three bridges published world-frame twists on /odom/ground_truth, while
  robot_localization fuses vx / vy / vyaw in the child frame.
* MuJoCo cast its scan from 0.12 m above the base along the base heading;
  Bumperbot's laser is 0.154 m up and faces backwards.
* Every LaserScan claimed ``angle_max = pi`` for 360 samples starting at
  -pi, i.e. one more sample than it carried.
* Isaac Sim had no scan at all, and its reset command was silently dropped.
"""
import io
import json
import math
import os
import sys
import types
import unittest
from unittest import mock

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.dirname(os.path.dirname(_HERE))
for _path in (os.path.join(_SRC, "robot_lab_utils"),
              os.path.join(_SRC, "robot_lab_mujoco", "python"),
              os.path.join(_SRC, "robot_lab_pybullet", "python"),
              os.path.join(_SRC, "robot_lab_isaac", "python")):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from robot_lab_utils import sim_frames  # noqa: E402

# Bumperbot's laser mount, reduced to the joints that place it.
_BUMPERBOT_LASER_URDF = """
<robot name="bumperbot">
  <link name="base_footprint"/>
  <link name="base_link"/>
  <link name="laser_link"/>
  <link name="wheel_left_link"/>
  <joint name="base_joint" type="fixed">
    <parent link="base_footprint"/><child link="base_link"/>
    <origin xyz="0 0 0.033" rpy="0 0 0"/>
  </joint>
  <joint name="laser_joint" type="fixed">
    <parent link="base_link"/><child link="laser_link"/>
    <origin xyz="-0.0050526 -0.0023221 0.1208" rpy="0 0 3.14"/>
  </joint>
  <joint name="wheel_left_joint" type="continuous">
    <parent link="base_link"/><child link="wheel_left_link"/>
    <origin xyz="0 0.0701 0" rpy="0 0 0"/>
  </joint>
</robot>
"""


def _yaw_quaternion(yaw):
    return (math.cos(yaw / 2.0), 0.0, 0.0, math.sin(yaw / 2.0))


class SimFramesTests(unittest.TestCase):

    def assertVectorAlmostEqual(self, expected, actual, places=6):
        for e, a in zip(expected, actual):
            self.assertAlmostEqual(e, a, places=places)

    def test_quaternion_orders_round_trip(self):
        wxyz = (0.9, 0.1, 0.2, 0.3)
        xyzw = sim_frames.xyzw_from_wxyz(wxyz)
        self.assertEqual([0.1, 0.2, 0.3, 0.9], xyzw)
        self.assertEqual(wxyz, sim_frames.wxyz_from_xyzw(xyzw))

    def test_level_robot_is_identity_in_ros_order(self):
        self.assertEqual([0.0, 0.0, 0.0, 1.0],
                         sim_frames.xyzw_from_wxyz((1.0, 0.0, 0.0, 0.0)))

    def test_world_velocity_is_expressed_in_the_body_frame(self):
        # Facing +y and driving forward: world (0, 1, 0) is body (1, 0, 0).
        heading = _yaw_quaternion(math.pi / 2)
        self.assertVectorAlmostEqual(
            (1.0, 0.0, 0.0), sim_frames.world_to_body((0.0, 1.0, 0.0), heading))
        self.assertVectorAlmostEqual(
            (0.0, 0.0, 0.4), sim_frames.world_to_body((0.0, 0.0, 0.4), heading))

    def test_laser_offset_comes_from_the_description(self):
        position, quaternion = sim_frames.offset_from_root(
            _BUMPERBOT_LASER_URDF, "laser_link")
        self.assertVectorAlmostEqual((-0.0050526, -0.0023221, 0.1538), position)
        self.assertAlmostEqual(3.14, sim_frames.yaw_of(quaternion), places=6)

    def test_offsets_are_available_from_every_carrying_link(self):
        offsets = sim_frames.mounted_sensor_offsets(
            _BUMPERBOT_LASER_URDF, "laser_link")
        self.assertAlmostEqual(0.1538, offsets["base_footprint"][0][2])
        self.assertAlmostEqual(0.1208, offsets["base_link"][0][2])

    def test_unknown_sensor_link_has_no_offset(self):
        self.assertIsNone(
            sim_frames.offset_from_root(_BUMPERBOT_LASER_URDF, "camera_link"))
        self.assertEqual({}, sim_frames.mounted_sensor_offsets(
            _BUMPERBOT_LASER_URDF, "camera_link"))
        self.assertEqual({}, sim_frames.mounted_sensor_offsets("<robot", "x"))

    def test_odometry_is_re_expressed_at_the_base_when_another_body_is_reported(self):
        # Isaac reports base_link, 0.033 m above base_footprint, and a point
        # 0.1 m ahead so the lever arm matters while turning.
        offset = ((0.1, 0.0, 0.033), (1.0, 0.0, 0.0, 0.0))
        yaw = math.pi / 2
        reported = (1.0, 2.1, 0.033)  # base at (1, 2, 0) facing +y
        q = sim_frames.xyzw_from_wxyz(_yaw_quaternion(yaw))
        # Base drives forward at 0.3 m/s while turning at 1 rad/s: the
        # reported point moves at v + w x r = (0, 0.3, 0) + (-0.1, 0, 0).
        position, orientation, linear, angular = sim_frames.body_odometry(
            reported, q, (-0.1, 0.3, 0.0), (0.0, 0.0, 1.0), offset)
        self.assertVectorAlmostEqual((1.0, 2.0, 0.0), position)
        self.assertVectorAlmostEqual(q, orientation)
        self.assertVectorAlmostEqual((0.3, 0.0, 0.0), linear)
        self.assertVectorAlmostEqual((0.0, 0.0, 1.0), angular)

    def test_odometry_without_offset_only_rotates_the_twist(self):
        q = sim_frames.xyzw_from_wxyz(_yaw_quaternion(math.pi))
        position, orientation, linear, _ = sim_frames.body_odometry(
            (3.0, 4.0, 0.0), q, (-0.2, 0.0, 0.0), (0.0, 0.0, 0.0))
        self.assertVectorAlmostEqual((3.0, 4.0, 0.0), position)
        self.assertVectorAlmostEqual((0.2, 0.0, 0.0), linear)

    def test_pose_twist_stationary_body_does_not_integrate_solver_bias(self):
        measured = sim_frames.PoseTwist()
        for stamp in (0.0, 0.016, 0.032, 0.048):
            self.assertEqual(([0.0]*3, [0.0]*3),
                             measured.update(stamp, (1, 2, 0), (0, 0, 0, 1)))

    def test_pose_twist_body_direction_and_simulation_time(self):
        measured = sim_frames.PoseTwist()
        q = sim_frames.xyzw_from_wxyz(_yaw_quaternion(math.pi/2))
        measured.update(1.0, (1, 2, 0), q)
        linear, angular = measured.update(1.5, (1, 2.15, 0), q)
        self.assertVectorAlmostEqual((0.3, 0, 0), linear)
        self.assertVectorAlmostEqual((0, 0, 0), angular)

    def test_pose_twist_heading_wrap_and_quaternion_sign(self):
        measured = sim_frames.PoseTwist()
        measured.update(0.0, (0, 0, 0),
                        sim_frames.xyzw_from_wxyz(_yaw_quaternion(math.pi-.1)))
        q = sim_frames.xyzw_from_wxyz(_yaw_quaternion(-math.pi+.1))
        linear, angular = measured.update(.5, (0, 0, 0), [-v for v in q])
        self.assertVectorAlmostEqual((0, 0, .4), angular)
        self.assertEqual((linear, angular), measured.update(.5, (0, 0, 0), q))
        measured.reset()
        self.assertEqual(([0.0]*3, [0.0]*3), measured.update(.6, (10, 20, 0), q))

    def test_mounted_pose_follows_the_base_heading(self):
        offset = ((1.0, 0.0, 0.5), _yaw_quaternion(math.pi))
        position, quaternion = sim_frames.mounted_pose(
            (1.0, 2.0, 0.0), _yaw_quaternion(math.pi / 2), offset)
        self.assertVectorAlmostEqual((1.0, 3.0, 0.5), position)
        self.assertAlmostEqual(-math.pi / 2, sim_frames.yaw_of(quaternion))


def _mujoco_available():
    try:
        import mujoco  # noqa: F401
        from robot_lab_mujoco import mujoco_spawner  # noqa: F401
    except Exception:
        return False
    return True


@unittest.skipUnless(_mujoco_available(), "mujoco spawner unavailable")
class MujocoScanTests(unittest.TestCase):
    """The ray starts inside the robot, including a sensor body that was not
    fused into the base; only the wall may be reported."""

    MJCF = """
    <mujoco>
      <worldbody>
        <geom type="plane" size="10 10 0.1"/>
        <geom name="wall" type="box" pos="2 0 0.5" size="0.1 2 0.5"/>
        <body name="robot" pos="0 0 0.2">
          <freejoint/>
          <geom type="box" size="0.15 0.15 0.1"/>
          <body name="laser" pos="0 0 0">
            <geom type="cylinder" size="0.05 0.05"/>
          </body>
        </body>
      </worldbody>
    </mujoco>
    """

    @classmethod
    def setUpClass(cls):
        import mujoco
        import numpy as np
        from robot_lab_mujoco import mujoco_spawner
        cls.np = np
        cls.spawner = mujoco_spawner
        cls.model = mujoco.MjModel.from_xml_string(cls.MJCF)
        cls.data = mujoco.MjData(cls.model)
        mujoco.mj_forward(cls.model, cls.data)
        cls.robot = mujoco.mj_name2id(cls.model, mujoco.mjtObj.mjOBJ_BODY, "robot")

    def _ray(self, direction):
        geomid = self.np.zeros(1, dtype=self.np.int32)
        return self.spawner._ray_skipping_robot(
            self.model, self.data, [0.0, 0.0, 0.2],
            self.np.array(direction, dtype=float), self.robot, 12.0, geomid)

    def test_ray_reports_the_wall_not_the_robot(self):
        self.assertAlmostEqual(1.9, self._ray([1.0, 0.0, 0.0]), places=3)

    def test_ray_with_nothing_beyond_the_robot_reports_no_return(self):
        self.assertLess(self._ray([-1.0, 0.0, 0.0]), 0.0)

    def test_body_velocity_is_in_the_body_frame_not_the_inertial_frame(self):
        import mujoco
        model = mujoco.MjModel.from_xml_string("""
        <mujoco><option gravity="0 0 0"/><worldbody>
          <body name="b" euler="0 0 90">
            <freejoint/>
            <inertial pos="0.1 0 0" euler="0 14 17" mass="1" diaginertia="1 2 3"/>
            <geom type="sphere" size="0.05" contype="0" conaffinity="0"/>
          </body>
        </worldbody></mujoco>""")
        data = mujoco.MjData(model)
        body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "b")
        # Facing +y, moving +y and spinning about z: forward in its own frame.
        data.qvel[:6] = [0.0, 0.3, 0.0, 0.0, 0.0, 0.5]
        mujoco.mj_forward(model, data)
        angular, linear = self.spawner._body_frame_velocity(model, data, body)
        for expected, actual in zip((0.3, 0.0, 0.0), linear):
            self.assertAlmostEqual(expected, actual)
        self.assertAlmostEqual(0.5, angular[2])

    def test_mujoco_quaternion_of_a_level_body_is_identity_in_ros_order(self):
        self.assertEqual(
            [0.0, 0.0, 0.0, 1.0],
            sim_frames.xyzw_from_wxyz(self.data.xquat[self.robot]))


class IsaacScanTests(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        from robot_lab_isaac import isaac_runtime
        cls.runtime = isaac_runtime

    @staticmethod
    def _cast(hits_by_direction):
        """Fake raycast_all: reports (rigid_body, distance) hits per ray."""
        calls = []

        def cast(origin, direction, distance, report):
            calls.append((origin, direction, distance))
            key = (round(direction[0]), round(direction[1]))
            for body, hit_distance in hits_by_direction.get(key, ()):
                report(types.SimpleNamespace(rigid_body=body,
                                             distance=hit_distance))
        return cast, calls

    def test_robot_bodies_are_ignored_and_nearest_world_hit_wins(self):
        cast, _ = self._cast({(-1, 0): [("/World/base_link", 0.0),
                                        ("/World/map/far", 3.0),
                                        ("/World/map/near", 1.5)]})
        ranges = self.runtime._scan_ranges(
            cast, (0, 0, 0.15), 0.0, 4, 0.12, 12.0, {"/World/base_link"})
        # Four rays from -pi: -x, -y, +x, +y.
        self.assertAlmostEqual(1.5, ranges[0])
        self.assertTrue(all(math.isinf(r) for r in ranges[1:]))

    def test_hits_are_clamped_to_range_min_and_beyond_range_max_is_inf(self):
        cast, calls = self._cast({(-1, 0): [("/World/map/wall", 0.05)],
                                  (1, 0): [("/World/map/wall", 12.0)]})
        ranges = self.runtime._scan_ranges(cast, (0, 0, 0), 0.0, 4, 0.12,
                                           12.0, set())
        self.assertAlmostEqual(0.12, ranges[0])
        self.assertTrue(math.isinf(ranges[2]))
        self.assertEqual(12.0, calls[0][2])

    def test_scan_heading_is_the_laser_heading(self):
        cast, calls = self._cast({})
        self.runtime._scan_ranges(cast, (0, 0, 0), math.pi / 2, 4, 0.1, 5.0,
                                  set())
        first = calls[0][1]  # yaw - pi = -pi/2 -> -y
        self.assertAlmostEqual(0.0, first[0])
        self.assertAlmostEqual(-1.0, first[1])

    def test_runtime_frame_math_matches_the_shared_helper(self):
        offset = [[-0.0050526, -0.0023221, 0.1538],
                  list(_yaw_quaternion(3.14))]
        for yaw in (0.0, 0.8, -2.2):
            base_q = _yaw_quaternion(yaw)
            origin, scan_yaw = self.runtime._mounted_origin_and_yaw(
                (1.0, -2.0, 0.0), base_q, offset)
            expected, quaternion = sim_frames.mounted_pose(
                (1.0, -2.0, 0.0), base_q, offset)
            for e, a in zip(expected, origin):
                self.assertAlmostEqual(e, a)
            self.assertAlmostEqual(
                math.cos(sim_frames.yaw_of(quaternion)), math.cos(scan_yaw))
            self.assertAlmostEqual(
                math.sin(sim_frames.yaw_of(quaternion)), math.sin(scan_yaw))

    def test_reset_command_reaches_the_runtime_loop(self):
        reader = self.runtime._StdinReader()
        stdin = io.StringIO('{"cmd_vel": [0.2, 0.1]}\n{"reset": true}\n')
        with mock.patch.object(self.runtime.sys, "stdin", stdin):
            reader.run()
        self.assertTrue(reader.reset_requested)
        self.assertEqual([0.2, 0.1], reader.cmd)
        self.assertTrue(reader.stop)  # EOF

    def test_spawn_and_odometry_use_the_same_root_frame(self):
        # An importer may choose an offset/rotated rigid body. Converting
        # its spawn back to the URDF root must recover the GUI selection.
        offset = ((0.1, -0.02, 0.033), _yaw_quaternion(0.4))
        cfg = dict(spawn_x=1.0, spawn_y=2.0, spawn_z=0.0,
                   spawn_yaw=math.pi / 2, root_offsets={"base_link": offset})
        position, quaternion = self.runtime._spawn_body_pose(cfg, "base_link")
        self.assertAlmostEqual(0.033, position[2])
        recovered, orientation, _, _ = sim_frames.body_odometry(
            position, sim_frames.xyzw_from_wxyz(quaternion),
            (0, 0, 0), (0, 0, 0), offset)
        for expected, actual in zip((1.0, 2.0, 0.0), recovered):
            self.assertAlmostEqual(expected, actual)
        self.assertAlmostEqual(math.pi / 2,
            sim_frames.yaw_of(sim_frames.wxyz_from_xyzw(orientation)))


class PybulletScanTests(unittest.TestCase):
    """rayTestBatch hits are (body, link, fraction, position, normal); the
    bridge read the position as the fraction, so every range was inf."""

    @classmethod
    def setUpClass(cls):
        try:
            from robot_lab_pybullet import pybullet_spawner
        except Exception as exc:  # pragma: no cover - environment dependent
            raise unittest.SkipTest("pybullet spawner unavailable: %s" % exc)
        cls.scan = staticmethod(pybullet_spawner._planar_scan)
        cls.scan_limit = staticmethod(pybullet_spawner._scan_max_passes)

    def test_only_self_hits_consume_the_extra_f100_passes(self):
        batches = []

        def batch(froms, tos):
            batches.append(len(froms))
            if len(batches) == 1:
                # First ray reaches an obstacle immediately. Only the second
                # grazes the robot five times before reaching the table.
                return [(2, -1, .1), (1, 2, 0.)]
            return [(1, 2, 0.)] if len(batches) <= 5 else [(3, -1, .5)]

        def cast(config):
            batches.clear()
            return self.scan(batch, (0, 0, 0), 0., 2, .12, 10., 1, self.scan_limit(config))

        self.assertEqual(cast({}), [1., math.inf])
        self.assertEqual(batches, [2, 1, 1, 1])
        first, second = cast({'pybullet_scan_max_passes': 16})
        self.assertEqual(batches, [2, 1, 1, 1, 1, 1])
        self.assertEqual(first, 1.)
        self.assertAlmostEqual(second, .005 + (10. - .005) / 2)

    def test_scan_passes_are_bounded(self):
        for invalid in (False, True, 0, -1, 1.5, '4', 17):
            with self.assertRaises(ValueError):
                self.scan_limit({'pybullet_scan_max_passes': invalid})

    def test_hit_fraction_becomes_a_range(self):
        def batch(froms, tos):
            return [(7, -1, 0.25, (9, 9, 9), (0, 0, 1)) for _ in froms]
        ranges = self.scan(batch, (0, 0, 0.15), 0.0, 8, 0.12, 12.0, robot_id=1)
        self.assertEqual([3.0] * 8, ranges)

    def test_robot_self_hits_are_cast_again_from_beyond(self):
        calls = []

        def batch(froms, tos):
            calls.append(froms)
            if len(calls) == 1:  # inside the laser housing
                return [(1, 3, 0.01, (0, 0, 0), (0, 0, 1)) for _ in froms]
            return [(-1, -1, 1.0, (0, 0, 0), (0, 0, 0)) if i % 2 else
                    (5, -1, 0.5, (0, 0, 0), (0, 0, 1))
                    for i, _ in enumerate(froms)]
        ranges = self.scan(batch, (0, 0, 0), 0.0, 4, 0.12, 10.0, robot_id=1)
        self.assertEqual(2, len(calls))
        self.assertAlmostEqual(0.101, calls[1][0][0] * -1, places=6)
        self.assertAlmostEqual(0.101 + 0.5 * (10.0 - 0.101), ranges[0])
        self.assertTrue(math.isinf(ranges[1]))


class UrdfContactTests(unittest.TestCase):

    def test_gazebo_friction_is_read_per_link(self):
        from robot_lab_utils.urdf_contact import gazebo_link_friction
        urdf = ('<robot name="r"><link name="caster"/>'
                '<gazebo reference="caster"><mu1>0.1</mu1><mu2>0.3</mu2></gazebo>'
                '<gazebo reference="wheel"><mu2>2</mu2></gazebo>'
                '<gazebo><plugin filename="x"/></gazebo>'
                '<gazebo reference="bad"><mu1>high</mu1></gazebo></robot>')
        self.assertEqual({"caster": 0.1, "wheel": 2.0}, gazebo_link_friction(urdf))
        self.assertEqual({}, gazebo_link_friction("<robot"))


class PybulletDriveTests(unittest.TestCase):
    """Bumperbot turns at the commanded rate once its casters slide."""

    @classmethod
    def setUpClass(cls):
        try:
            import pybullet  # noqa: F401
            from ament_index_python.packages import get_package_share_directory
            from robot_lab_pybullet import pybullet_spawner
            get_package_share_directory("robot_lab_robots")
        except Exception as exc:  # pragma: no cover - environment dependent
            raise unittest.SkipTest("pybullet / workspace unavailable: %s" % exc)
        cls.spawner = pybullet_spawner

    def _turn_rate(self, use_description_friction):
        import re
        import tempfile
        import pybullet as p
        import pybullet_data
        from ament_index_python.packages import get_package_share_directory as share
        from robot_lab_utils.urdf_contact import gazebo_link_friction
        sp = self.spawner
        text = sp._xacro_to_urdf(os.path.join(
            share("robot_lab_robots"), "bumperbot/urdf/bumperbot.urdf.xacro"))
        text = sp._rewrite_package_uris(text, {
            name: share(name) for name in set(re.findall(r"package://([^/]+)/", text))})
        friction = gazebo_link_friction(text)
        with tempfile.NamedTemporaryFile("w", suffix=".urdf", delete=False) as handle:
            handle.write(sp._strip_gazebo_tags(text))
        client = p.connect(p.DIRECT)
        try:
            p.setGravity(0, 0, -9.81)
            p.setTimeStep(1.0 / 240.0)
            p.loadURDF(os.path.join(pybullet_data.getDataPath(), "plane.urdf"))
            robot = p.loadURDF(handle.name, [0, 0, 0],
                               flags=p.URDF_USE_INERTIA_FROM_FILE)
            links, joints = {}, {}
            for index in range(p.getNumJoints(robot)):
                info = p.getJointInfo(robot, index)
                joints[info[1].decode()] = index
                links[info[12].decode()] = index
            if use_description_friction:
                self.assertIn("caster_front_link",
                              sp._apply_link_friction(robot, links, friction))
            for _ in range(240):
                p.stepSimulation()
            _, start = p.getBasePositionAndOrientation(robot)
            for _ in range(720):
                p.setJointMotorControl2(robot, joints["wheel_left_joint"],
                                        p.VELOCITY_CONTROL, targetVelocity=3.0, force=5.0)
                p.setJointMotorControl2(robot, joints["wheel_right_joint"],
                                        p.VELOCITY_CONTROL, targetVelocity=6.09, force=5.0)
                p.stepSimulation()
            _, end = p.getBasePositionAndOrientation(robot)
        finally:
            p.disconnect(client)
            os.unlink(handle.name)
        yaw = lambda q: p.getEulerFromQuaternion(q)[2]  # noqa: E731
        return math.remainder(yaw(end) - yaw(start), 2 * math.pi) / 3.0

    def test_description_friction_brings_turn_rate_close_to_command(self):
        default_rate = self._turn_rate(False)
        rate = self._turn_rate(True)
        self.assertGreater(rate, default_rate)
        self.assertGreater(rate, 0.5)  # command 0.6 rad/s


class CameraModelTests(unittest.TestCase):
    """The simulated RGB-D cameras must match the Gazebo OAK-D sensor."""

    def setUp(self):
        from robot_lab_utils import camera_model
        self.cm = camera_model

    def test_intrinsics_follow_the_horizontal_field_of_view(self):
        fx, fy, cx, cy = self.cm.intrinsics(320, 240, 1.25)
        self.assertAlmostEqual(160.0 / math.tan(0.625), fx)
        # Pixel centres at u + 0.5: the optical axis is at (159.5, 119.5).
        self.assertEqual((fx, 159.5, 119.5), (fy, cx, cy))
        vertical = self.cm.vertical_fov(1.25, 320, 240)
        self.assertAlmostEqual(120.0, math.tan(vertical / 2.0) * fy)

    def test_tiny_renderer_axis_is_half_a_pixel_right_and_down(self):
        # PyBullet's TinyRenderer: measured (160.0, 119.0) for 320 x 240.
        fx, fy, cx, cy = self.cm.intrinsics(320, 240, 1.25, self.cm.TINY_RENDERER)
        self.assertEqual((160.0, 119.0), (cx, cy))
        self.assertEqual(self.cm.intrinsics(320, 240, 1.25)[0], fx)
        with self.assertRaises(ValueError):
            self.cm.intrinsics(320, 240, 1.25, 'other')

    def test_opengl_camera_looks_along_the_link_x_axis(self):
        rotation = self.cm.LINK_TO_OPENGL_CAMERA
        forward = sim_frames.rotate((0.0, 0.0, -1.0), rotation)
        up = sim_frames.rotate((0.0, 1.0, 0.0), rotation)
        for expected, actual in zip((1.0, 0.0, 0.0), forward):
            self.assertAlmostEqual(expected, actual)
        for expected, actual in zip((0.0, 0.0, 1.0), up):
            self.assertAlmostEqual(expected, actual)

    def test_depth_buffer_is_linearised_to_metres(self):
        near, far = 0.3, 100.0
        self.assertAlmostEqual(near, self.cm.linear_depth(0.0, near, far))
        self.assertAlmostEqual(far, self.cm.linear_depth(1.0, near, far))
        z_buffer = (far - far * near / 2.0) / (far - near)
        self.assertAlmostEqual(2.0, self.cm.linear_depth(z_buffer, near, far))


class PybulletCameraTests(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        try:
            import pybullet  # noqa: F401
            from robot_lab_pybullet import pybullet_spawner
        except Exception as exc:  # pragma: no cover - environment dependent
            raise unittest.SkipTest("pybullet spawner unavailable: %s" % exc)
        cls.spawner = pybullet_spawner

    def test_rgbd_render_has_metric_depth_and_upright_rows(self):
        import pybullet as p
        import pybullet_data
        camera = {"width": 160, "height": 120, "horizontal_fov": 1.25,
                  "near": 0.3, "far": 100.0}
        client = p.connect(p.DIRECT)
        try:
            p.loadURDF(os.path.join(pybullet_data.getDataPath(), "plane.urdf"))
            rgb, depth = self.spawner._render_rgbd((0, 0, 0.5), (0, 0, 0, 1), camera)
            self.assertEqual((120, 160, 3), rgb.shape)
            self.assertEqual("float32", str(depth.dtype))
            # Level camera over a floor: sky in the top row, floor in the bottom.
            self.assertTrue(all(math.isinf(v) for v in depth[0]))
            self.assertTrue(all(math.isfinite(v) for v in depth[-1]))
            wall = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.1, 3.0, 2.0])
            p.createMultiBody(0, wall, p.createVisualShape(
                p.GEOM_BOX, halfExtents=[0.1, 3.0, 2.0]), [2.1, 0.0, 2.0])
            _, depth = self.spawner._render_rgbd((0, 0, 0.5), (0, 0, 0, 1), camera)
            self.assertAlmostEqual(2.0, float(depth[60, 80]), delta=0.02)
        finally:
            p.disconnect(client)

    def test_stationary_camera_uses_the_declared_optical_axes(self):
        import numpy as np
        import pybullet as p

        camera = {'width': 160, 'height': 120, 'horizontal_fov': 1.25,
                  'near': .1, 'far': 10.}
        pose = ((0., 0., 1.), (1., 0., 0., 0.))  # optical +Z points down
        camera['workcell_pose'] = pose
        client = p.connect(p.DIRECT)
        try:
            box = p.createVisualShape(p.GEOM_BOX, halfExtents=[.06, .05, .25],
                                      rgbaColor=[1., 0., 0., 1.], physicsClientId=client)
            p.createMultiBody(baseMass=0, baseVisualShapeIndex=box, basePosition=[.25, .10, .25],
                              physicsClientId=client)
            _, depth = self.spawner._render_rgbd(*pose, camera, client=client)
            rows, columns = np.where(np.isclose(depth, .5, atol=.002))
            self.assertGreater(len(rows), 100)
            self.assertLess(float(rows.mean()), 60.)
            self.assertGreater(float(columns.mean()), 80.)
        finally:
            p.disconnect(client)


@unittest.skipUnless(_mujoco_available(), "mujoco spawner unavailable")
class MujocoCameraTests(unittest.TestCase):

    MJCF = """
    <mujoco>
      <worldbody>
        <light pos="0 0 3"/>
        <geom type="plane" size="10 10 0.1"/>
        <geom type="box" pos="2.1 0 1" size="0.1 3 1"/>
        <body name="robot" pos="0 0 0">
          <freejoint/>
          <geom type="box" size="0.05 0.05 0.05" pos="0 0 0.05"/>
        </body>
      </worldbody>
    </mujoco>
    """

    @classmethod
    def setUpClass(cls):
        from robot_lab_mujoco import mujoco_spawner
        cls.spawner = mujoco_spawner

    def _model(self):
        import mujoco
        offset = ((0.06, 0.0, 0.5), (1.0, 0.0, 0.0, 0.0))
        mjcf = self.spawner._add_camera_to_base(self.MJCF, "cam", offset, 43.0)
        self.assertEqual(mjcf, self.spawner._add_camera_to_base(mjcf, "cam", offset, 43.0))
        model = mujoco.MjModel.from_xml_string(mjcf)
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        return mujoco, model, data

    def test_camera_rides_the_base_and_looks_forward(self):
        mujoco, model, data = self._model()
        cam = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "cam")
        self.assertGreaterEqual(cam, 0)
        for expected, actual in zip((0.06, 0.0, 0.5), data.cam_xpos[cam]):
            self.assertAlmostEqual(expected, actual)
        forward = -data.cam_xmat[cam].reshape(3, 3)[:, 2]
        for expected, actual in zip((1.0, 0.0, 0.0), forward):
            self.assertAlmostEqual(expected, actual)

    def test_depth_render_is_metric_when_opengl_is_available(self):
        mujoco, model, data = self._model()
        model.vis.map.znear = 0.3 / model.stat.extent
        try:
            renderer = mujoco.Renderer(model, 120, 160)
        except Exception as exc:  # pragma: no cover - host dependent
            self.skipTest("no OpenGL context: %s" % exc)
        renderer.enable_depth_rendering()
        renderer.update_scene(data, camera="cam")
        depth = renderer.render()
        renderer.close()
        self.assertAlmostEqual(1.94, float(depth[60, 80]), delta=0.02)


class IsaacCameraTests(unittest.TestCase):
    """The Isaac runtime renders the OAK-D through a USD camera and sends
    frames to the ROS spawner as base64 over the event FIFO."""

    @classmethod
    def setUpClass(cls):
        from robot_lab_isaac import isaac_runtime
        cls.runtime = isaac_runtime

    def test_apertures_reproduce_the_horizontal_field_of_view(self):
        from robot_lab_utils import camera_model
        horizontal, vertical = self.runtime._camera_apertures(1.25, 320, 240, 18.0)
        self.assertAlmostEqual(1.25, 2.0 * math.atan(horizontal / 36.0))
        self.assertAlmostEqual(camera_model.vertical_fov(1.25, 320, 240),
                               2.0 * math.atan(vertical / 36.0))

    def test_usd_camera_rotation_matches_the_shared_camera_model(self):
        from robot_lab_utils import camera_model
        self.assertEqual(camera_model.LINK_TO_OPENGL_CAMERA,
                         self.runtime._LINK_TO_USD_CAMERA)

    def test_world_camera_uses_optical_axes_without_a_robot_carrier(self):
        from unittest.mock import Mock

        stage = Mock()
        parent, xyz, rotation = self.runtime._camera_mount(
            {'workcell_pose': [.5, -.25, .95, 0., 1., 0., 0.]}, None, stage)
        self.assertIs(parent, stage.GetPseudoRoot.return_value)
        self.assertEqual([.5, -.25, .95], xyz)
        # Looking straight down is the USD identity (either quaternion sign).
        self.assertEqual(1., abs(rotation[0]))
        self.assertEqual([0., 0., 0.], list(rotation[1:]))
        stage.Traverse.assert_not_called()

    def test_workcell_tf_and_renderer_use_the_same_pose(self):
        from unittest.mock import Mock, patch
        from robot_lab_isaac.isaac_spawner import IsaacSpawner
        from robot_lab_utils.camera_model import WORKCELL_RGBD_FRAME

        pose = [.5, -.25, .95, 0., 1., 0., 0.]
        params = dict(workcell_rgbd_pose=json.dumps(pose), camera_rate=5., camera_link_name='',
                      camera_width=320, camera_height=240, camera_horizontal_fov=1.25,
                      camera_near=.1, camera_far=8., drive_config='{}')
        node = Mock(_camera=None)
        node.get_parameter.side_effect = lambda name: Mock(value=params[name])
        with patch('tf2_ros.StaticTransformBroadcaster') as tf:
            config = IsaacSpawner._camera_config(node, '')
            msg = tf.return_value.sendTransform.call_args.args[0]
            self.assertEqual('world', msg.header.frame_id)
            self.assertEqual(WORKCELL_RGBD_FRAME, msg.child_frame_id)
            self.assertEqual(config['workcell_pose'], pose)
            self.assertEqual(msg.transform.translation.z, pose[2])
            self.assertEqual(msg.transform.rotation.x, pose[4])
            params['workcell_rgbd_pose'] = json.dumps(pose[:3] + [0.] * 4)
            with self.assertRaisesRegex(ValueError, 'unit WXYZ'):
                IsaacSpawner._camera_config(node, '')

    def test_secondary_world_camera_preserves_main_and_routes_the_runtime_frame(self):
        from unittest.mock import Mock, patch
        import numpy as np
        from robot_lab_isaac.isaac_spawner import IsaacSpawner
        from robot_lab_utils.camera_model import PICKUP_RGBD, WORKCELL_RGBD_FRAME

        pose = [1.36, 0., .97, 0., 1., 0., 0.]
        params = dict(wrist_camera_link_name='', wrist_camera_rate=0., pickup_rgbd_pose=json.dumps(pose))
        main = dict(rate=5., width=3, height=2, horizontal_fov=1.25, near=.1, far=8., link='oakd')
        node = Mock(_camera=main, _wrist_camera=None)
        node.get_parameter.side_effect = lambda name: Mock(value=params[name])
        pubs = {}
        node.create_publisher.side_effect = lambda kind, topic, depth: pubs.setdefault(topic, Mock())
        with patch('tf2_ros.StaticTransformBroadcaster') as tf:
            config = IsaacSpawner._secondary_camera_config(node, '')
            msg = tf.return_value.sendTransform.call_args.args[0]
            self.assertEqual(WORKCELL_RGBD_FRAME, msg.child_frame_id)
        self.assertEqual(config['workcell_pose'], pose)
        self.assertNotIn('workcell_pose', main)
        self.assertIs(node._camera, main)
        self.assertEqual(set(pubs), set(PICKUP_RGBD.values()))
        frame = self.runtime._encode_rgbd(np.zeros((2, 3, 4), dtype=np.uint8),
                                          np.ones((2, 3), dtype=np.float32), 3, 2, 8.)
        IsaacSpawner._publish_rgbd(node, dict(frame, camera='wrist', t=1.25))
        for pub in pubs.values():
            header = pub.publish.call_args.args[0].header
            self.assertEqual(WORKCELL_RGBD_FRAME, header.frame_id)
            self.assertEqual(250000000, header.stamp.nanosec)
        node._rgb_pub.publish.assert_not_called()
        params.update(wrist_camera_link_name='tool', wrist_camera_rate=5.)
        with self.assertRaisesRegex(ValueError, 'second Isaac camera'):
            IsaacSpawner._secondary_camera_config(node, '')
        params.update(pickup_rgbd_pose='', wrist_camera_link_name='', wrist_camera_rate=0.)
        self.assertIsNone(IsaacSpawner._secondary_camera_config(node, ''))

    def test_secondary_wrist_keeps_its_link_and_topics(self):
        from unittest.mock import Mock, patch
        from robot_lab_isaac.isaac_spawner import IsaacSpawner
        from robot_lab_utils.camera_model import WRIST_RGBD

        params = dict(wrist_camera_link_name='tool', wrist_camera_rate=5., pickup_rgbd_pose='',
                      wrist_camera_width=320, wrist_camera_height=240, wrist_camera_horizontal_fov=1.25,
                      wrist_camera_near=.1, wrist_camera_far=8.)
        node = Mock(_camera={'link': 'head'}, _wrist_camera=None)
        node.get_parameter.side_effect = lambda name: Mock(value=params[name])
        offsets = {'tool': ([0., 0., 0.], [1., 0., 0., 0.])}
        with patch('robot_lab_utils.sim_frames.rigid_sensor_offsets', return_value=offsets):
            config = IsaacSpawner._secondary_camera_config(node, '')
        self.assertEqual(config['rigid_carriers'], ['tool'])
        self.assertNotIn('workcell_pose', config)
        self.assertEqual({call.args[1] for call in node.create_publisher.call_args_list},
                         set(WRIST_RGBD.values()))

    def test_frames_round_trip_to_the_spawner(self):
        try:
            import numpy as np
            from robot_lab_isaac.isaac_spawner import decode_rgbd_event
        except Exception as exc:  # pragma: no cover - ROS environment only
            self.skipTest("isaac spawner unavailable: %s" % exc)
        rgba = np.zeros((2, 3, 4), dtype=np.uint8)
        rgba[..., 0] = 200
        rgba[1, 2] = (1, 2, 3, 255)
        depth = np.array([[1.5, np.inf, 0.0], [200.0, np.nan, 2.25]],
                         dtype=np.float32)
        frame = self.runtime._encode_rgbd(rgba, depth, 3, 2, far=100.0)
        json.dumps(frame)  # must survive the JSON event channel
        frame.update(event="rgbd", t=4.5)
        t, rgb, decoded = decode_rgbd_event(frame)
        self.assertEqual(4.5, t)
        self.assertEqual((2, 3, 3), rgb.shape)
        self.assertEqual([1, 2, 3], rgb[1, 2].tolist())
        self.assertEqual(200, int(rgb[0, 0, 0]))
        self.assertEqual(1.5, float(decoded[0, 0]))
        self.assertEqual(2.25, float(decoded[1, 2]))
        # No return, zero, beyond the far clip and NaN all read as inf.
        for row, col in ((0, 1), (0, 2), (1, 0), (1, 1)):
            self.assertTrue(math.isinf(decoded[row, col]))

    def test_annotators_without_an_image_yet_send_nothing(self):
        import numpy as np
        self.assertIsNone(self.runtime._encode_rgbd(
            np.zeros(0), np.zeros(0), 320, 240, 100.0))


class LaserScanGeometryTests(unittest.TestCase):
    """angle_min + (n - 1) * increment must equal angle_max."""

    def test_isaac_scan_message_describes_its_own_samples(self):
        try:
            from robot_lab_isaac.isaac_spawner import IsaacSpawner
        except Exception as exc:  # pragma: no cover - ROS environment only
            self.skipTest("isaac spawner unavailable: %s" % exc)
        parameters = {"laser_link_name": "laser_link", "scan_rate": 5.0,
                      "scan_range_min": 0.12, "scan_range_max": 12.0}
        published = []
        node = types.SimpleNamespace(
            get_parameter=lambda name: types.SimpleNamespace(
                value=parameters[name]),
            _scan_pub=types.SimpleNamespace(publish=published.append))
        IsaacSpawner._publish_scan(node, {"t": 2.25, "ranges": [1.0] * 360})
        msg = published[0]
        self.assertEqual("laser_link", msg.header.frame_id)
        self.assertEqual(2, msg.header.stamp.sec)
        samples = round((msg.angle_max - msg.angle_min) / msg.angle_increment) + 1
        self.assertEqual(360, samples)
        self.assertEqual(360, len(msg.ranges))


if __name__ == "__main__":
    unittest.main()
