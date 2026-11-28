"""Native geometry bounds include actual carried geometry and follow source FK."""
import math
from types import SimpleNamespace

import numpy as np
import pytest

mj = pytest.importorskip('mujoco')
from robot_lab_utils.native_footprint import collision_footprint, loaded_navigation_footprint


@pytest.fixture
def plant():
    model = mj.MjModel.from_xml_string('''<mujoco><worldbody>
      <geom type="plane" size="10 10 .1"/>
      <body name="base" pos="0 0 .2"><freejoint/>
        <geom type="box" size=".2 .15 .1" mass="2"/>
        <body name="arm" pos=".3 0 .2"><joint type="slide" axis="1 0 0"/>
          <geom type="box" size=".15 .04 .04" mass=".1"/></body></body>
      <body name="payload" pos=".7 0 .4"><freejoint/>
        <geom type="box" size=".12 .08 .06" mass=".2"/>
        <body pos=".2 0 0"><geom type="sphere" size=".05" mass=".01"/></body></body>
      <body name="unrelated" pos="20 0 .4"><freejoint/>
        <geom type="sphere" size=".1" mass=".1"/></body>
      </worldbody></mujoco>''')
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    return model, data


def test_payload_union_encloses_whole_compound_object_and_excludes_world(plant):
    model, data = plant
    unloaded = collision_footprint(model, data, 1, 3, padding=0.)
    loaded = collision_footprint(model, data, 1, 3, payload=3, padding=0.)
    assert max(x for x, y in unloaded)==pytest.approx(.45)
    assert max(x for x, y in loaded)==pytest.approx(.95)
    assert max(x for x, y in loaded)<1.   # unrelated object and infinite plane excluded
    assert min(x for x, y in loaded)==pytest.approx(-.2)
    # Merely computing/publishing a footprint does not move or weld any state.
    np.testing.assert_array_equal(data.qpos, model.qpos0)


def test_footprint_changes_with_actual_arm_and_payload_pose(plant):
    model, data = plant
    before = collision_footprint(model, data, 1, 3, payload=3, padding=0.)
    data.qpos[7] = 1.1  # arm slide
    mj.mj_forward(model, data)
    after = collision_footprint(model, data, 1, 3, payload=3, padding=0.)
    assert max(x for x, y in after)>max(x for x, y in before)+.5


def test_translation_and_yaw_do_not_change_base_local_bounds(plant):
    model, data = plant
    original = np.array(collision_footprint(model, data, 1, 3, payload=3))
    # Apply the same rigid world transform to all free bodies.
    for joint in range(model.njnt):
        if model.jnt_type[joint]!=mj.mjtJoint.mjJNT_FREE:
            continue
        index = model.jnt_qposadr[joint]
        x, y = data.qpos[index:index+2]
        data.qpos[index:index+2] = [3-y, 4+x]
        data.qpos[index+3:index+7] = [math.sqrt(.5), 0, 0, math.sqrt(.5)]
    mj.mj_forward(model, data)
    rotated = np.array(collision_footprint(model, data, 1, 3, payload=3))
    from shapely.geometry import Polygon
    assert Polygon(original).hausdorff_distance(Polygon(rotated)) < 1e-12


def test_missing_collision_or_invalid_payload_is_refused(plant):
    model, data = plant
    with pytest.raises(ValueError):
        collision_footprint(model, data, 1, 3, payload=2)
    with pytest.raises(ValueError,match='independent free'):
        collision_footprint(model, data, 1, 3, payload=4)
    model.geom_contype[2:] = 0
    model.geom_conaffinity[2:] = 0
    with pytest.raises(ValueError,match='no physical collision'):
        collision_footprint(model, data, 1, 3, payload=3)


def test_loaded_envelope_preserves_receipts_only_while_containing_measured_hull(plant):
    from shapely.geometry import Polygon
    from robot_lab_utils.footprint_receipts import FootprintReceipts

    model, data = plant
    payload_index = model.jnt_qposadr[model.body_jntadr[3]]
    points = collision_footprint(model, data, 1, 3, payload=3)
    envelope = loaded_navigation_footprint(points)
    receipts = FootprintReceipts()
    receipts.expect(envelope, 1., 3)
    transformed = [[2. - y, 3. + x] for x, y in receipts.expected]
    for consumer, frame in [('local', 'odom'), ('global', 'map')]:
        assert receipts.observe(consumer, frame, 1.1, transformed, 1.1, 101.)
    assert receipts.ready(1.1, 101.)

    # A small change in the actual payload pose does not revoke either consumer.
    data.qpos[payload_index] += .005
    mj.mj_forward(model, data)
    points = collision_footprint(model, data, 1, 3, payload=3)
    retained = loaded_navigation_footprint(points, envelope)
    assert retained == envelope and Polygon(retained).covers(Polygon(points))
    receipts.expect(retained, 1.2, 3)
    assert receipts.ready(1.2, 101.1)

    # A physically larger projection must be reacknowledged by both costmaps.
    data.qpos[payload_index] += .050
    mj.mj_forward(model, data)
    points = collision_footprint(model, data, 1, 3, payload=3)
    expanded = loaded_navigation_footprint(points, envelope)
    assert expanded != envelope and Polygon(expanded).covers(Polygon(points))
    receipts.expect(expanded, 1.3, 3)
    assert not receipts.ready(1.3, 101.2)

    # Stowing closes up an over-wide envelope before requesting a drive.
    data.qpos[payload_index] -= .055
    mj.mj_forward(model, data)
    points = collision_footprint(model, data, 1, 3, payload=3)
    stowed = loaded_navigation_footprint(points, expanded)
    assert Polygon(expanded).covers(Polygon(points))
    assert Polygon(stowed).covers(Polygon(points))
    assert max(x for x, _ in stowed) < max(x for x, _ in expanded) - .04


def test_payload_interlock_requires_matching_fresh_generation():
    pytest.importorskip('control_msgs.action')
    from robot_lab_mujoco.native_mobile_control import NativeStretchControl
    state = SimpleNamespace(node=SimpleNamespace(mobile_tasks=SimpleNamespace(payload_body=3)),
        data=SimpleNamespace(time=10.), footprint_payload=3, footprint_time=9.5, footprint_error='')
    state.payload_geometry_ready = lambda: NativeStretchControl.payload_geometry_ready(state)
    assert NativeStretchControl.payload_footprint_ready(state)
    state.footprint_payload = None
    assert not NativeStretchControl.payload_footprint_ready(state)
    state.footprint_payload = 3
    state.footprint_time = 9.
    assert not NativeStretchControl.payload_footprint_ready(state)
    state.footprint_time = 11.
    assert not NativeStretchControl.payload_footprint_ready(state)  # reset/backward clock
    state.footprint_time = 10.
    state.footprint_error = 'bad bounds'
    assert not NativeStretchControl.payload_footprint_ready(state)
    state.node.mobile_tasks.payload_body = None
    assert NativeStretchControl.payload_footprint_ready(state)  # prior unloaded control unchanged


def test_navigation_can_resume_only_after_bounded_footprint_renewal():
    from robot_lab_mujoco.native_mobile_tasks import NativeMobileTasks

    events = []
    measured = SimpleNamespace(time=3., ready=False, valid=True)
    state = SimpleNamespace(
        footprint_wait_since=None, state={}, node=SimpleNamespace(data=measured),
        mobile=SimpleNamespace(payload_footprint_ready=lambda: measured.ready,
                               payload_geometry_ready=lambda: measured.valid),
        halt_base=lambda: events.append('halt'),
        cancel=lambda reason, **kwargs: events.append(kwargs['failed']),
        record_navigation_footprint=lambda: events.append('receipt'),
    )
    check = NativeMobileTasks.waiting_for_navigation_footprint
    assert check(state, 100.) and events == ['halt', 'receipt']
    measured.ready = True
    assert not check(state, 100.5) and state.footprint_wait_since is None
    measured.ready = False
    assert check(state, 101.)
    measured.time += 2.5
    assert check(state, 102.) and events[-1] is True
    state.footprint_wait_since = None
    measured.valid = False
    assert check(state, 103.) and events[-1] is True  # invalid physical data fails immediately


def test_real_sensor_publisher_updates_both_costmaps_and_invalid_bounds_keep_gate_closed(plant):
    pytest.importorskip('geometry_msgs.msg')
    from robot_lab_mujoco.native_mobile_sensors import NativeMobileSensors
    model, data = plant
    emitted, errors = [[], []], []
    state = SimpleNamespace(footprint_time=-float('inf'), footprint_payload=None,
                            footprint_points=[], footprint_error='')
    sensors = NativeMobileSensors.__new__(NativeMobileSensors)
    sensors.model, sensors.data, sensors.base = model, data, 1
    sensors.node = SimpleNamespace(robot_bodies=3, mobile=state,
        mobile_tasks=SimpleNamespace(payload_body=3),
        get_logger=lambda: SimpleNamespace(error=lambda message, **kw: errors.append(message)))
    from robot_lab_utils.footprint_receipts import FootprintReceipts
    sensors.footprint_receipts=FootprintReceipts()
    sensors.footprints = [SimpleNamespace(publish=messages.append) for messages in emitted]
    sensors.footprint()
    assert all(len(messages)==1 for messages in emitted)
    assert state.footprint_payload==3 and state.footprint_time==data.time
    assert max(p.x for p in emitted[0][0].points)>.95
    assert not state.footprint_error
    model.geom_contype[2:] = 0
    model.geom_conaffinity[2:] = 0
    sensors.footprint()
    assert state.footprint_error and errors
    assert all(len(messages)==1 for messages in emitted)  # no bogus/shrunken envelope published


def test_navigation_camera_has_a_scene_alias_without_reparenting_its_optical_frame():
    from builtin_interfaces.msg import Time
    from scipy.spatial.transform import Rotation
    from robot_lab_mujoco.native_mobile_sensors import NativeMobileSensors
    from robot_lab_utils.camera_model import NATIVE_CAMERA_OPTICAL_FRAME, scene_optical_frame

    model = mj.MjModel.from_xml_string('''<mujoco><worldbody>
      <body pos="1 2 .3" quat=".707106781 0 0 .707106781">
        <camera pos=".2 0 .1" quat=".707106781 0 .707106781 0"/>
      </body></worldbody></mujoco>''')
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    captured = []
    sensors = NativeMobileSensors.__new__(NativeMobileSensors)
    sensors.model, sensors.data, sensors.mj = model, data, mj
    sensors.laser, sensors.camera, sensors.task = 1, 0, 'nav'
    sensors.node = SimpleNamespace(tf=SimpleNamespace(sendTransform=captured.extend))
    sensors.static_mounts(Time(sec=3))
    ordinary = next(item for item in captured if item.child_frame_id == NATIVE_CAMERA_OPTICAL_FRAME)
    assert ordinary.header.frame_id == 'native_body_1'
    alias = next(item for item in captured if item.child_frame_id == scene_optical_frame(NATIVE_CAMERA_OPTICAL_FRAME, True))
    assert alias.header.frame_id == 'native_world' and alias.header.stamp.sec == 3
    p, q = alias.transform.translation, alias.transform.rotation
    np.testing.assert_allclose([p.x, p.y, p.z], data.cam_xpos[0])
    np.testing.assert_allclose(Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix(),
                               data.cam_xmat[0].reshape(3, 3) @ np.diag([1., -1., -1.]), atol=1e-7)
    assert scene_optical_frame('external_camera_frame', True) == 'external_camera_frame'


def test_native_laser_preserves_environment_returns_and_masks_only_blocked_beams():
    from builtin_interfaces.msg import Time
    from robot_lab_mujoco.native_mobile_sensors import NativeMobileSensors

    model = mj.MjModel.from_xml_string('''<mujoco><worldbody>
      <body name="base"><body name="laser"><geom size=".01"/></body>
        <body pos=".2 0 .035"><geom size=".04"/></body></body>
      <geom pos="1 0 .035" size=".20"/>
      <geom pos="0 1 .035" size=".20"/>
      <body name="payload" pos="0 -1 .035"><freejoint/><geom size=".10"/></body>
    </worldbody></mujoco>''')
    data = mj.MjData(model)
    mj.mj_forward(model, data)
    observed = []
    sensors = NativeMobileSensors.__new__(NativeMobileSensors)
    sensors.model, sensors.data, sensors.mj = model, data, mj
    sensors.laser, sensors.scan_count = model.body('laser').id, 0
    sensors.scan_pub = SimpleNamespace(publish=observed.append)
    angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)
    sensors.directions = np.stack((np.cos(angles), np.sin(angles), np.zeros(360)), axis=1)
    task = SimpleNamespace(payload_body=model.body('payload').id, payload_confirmed=False)
    sensors.node = SimpleNamespace(robot_bodies=task.payload_body, mobile_tasks=task)
    sensors.scan(Time())
    scan = observed[-1].ranges
    assert scan[180] == -math.inf  # mast occludes geometry directly beyond it
    assert scan[270] == pytest.approx(.8)  # world geometry hit
    assert scan[90] == pytest.approx(.9)  # free world object hit
    assert scan[0] == math.inf  # genuine clear beam

    task.payload_confirmed = True
    sensors.scan(Time())
    assert observed[-1].ranges[90] == -math.inf
    assert observed[-1].ranges[270] == pytest.approx(.8)


def test_base_twist_uses_link_axes_and_origin_when_inertia_has_a_different_frame():
    from robot_lab_mujoco.native_mobile_control import NativeStretchControl

    model = mj.MjModel.from_xml_string('''<mujoco><worldbody>
      <body name="base"><freejoint/>
        <inertial pos="-.1 0 0" quat=".5 .5 -.5 .5" mass="1" diaginertia=".1 .1 .1"/>
        <geom size=".05"/>
      </body>
    </worldbody></mujoco>''')
    data = mj.MjData(model)
    data.qvel[:] = [.08, 0., 0., 0., 0., .2]
    mj.mj_forward(model, data)
    control = NativeStretchControl.__new__(NativeStretchControl)
    control.model, control.data, control.mj, control.base = model, data, mj, 1
    control.ramped = np.zeros(2)
    np.testing.assert_allclose(control.measured_twist(), [0., 0., .2, .08, 0., 0.], atol=1e-10)
    data.qvel[:3] = 0.
    mj.mj_forward(model, data)
    assert control.moving()
