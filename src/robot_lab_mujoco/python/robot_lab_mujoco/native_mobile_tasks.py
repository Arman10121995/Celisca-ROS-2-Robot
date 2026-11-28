"""Coordinated Nav2 and measured native articulation; no synthetic object success.

The executor lives with the native plant so base/arm ownership changes are
atomic with physics. Nav2 is an asynchronous ROS action, never a pose write.
"""
import hashlib
import copy
import json
import math
import os
from pathlib import Path
import time
import uuid
import threading
from types import SimpleNamespace

import numpy as np
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Time as TimeMessage
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from std_msgs.msg import String
from std_srvs.srv import Trigger

from robot_lab_utils.mobile_task import validate_task
from robot_lab_utils.native_control_kinematics import pad_midpoint
from robot_lab_utils.native_footprint import geometry_corners
from robot_lab_utils.object_custody import ObjectCustody
from robot_lab_utils.object_estimates import CAMERA_POSE_SOURCES, ObjectEstimates


CAMERA_APPROACH_MAX_AGE_S = 20.


class NativeMobileTasks:
    def __init__(self, node):
        self.node, self.mobile, self.arm = node, node.mobile, node.articulation
        self.steps, self.handle, self.pending = None, None, False
        self.object_candidates, self.finger_candidates = [], []
        self.support_candidates = {}
        model, data, mj = node.model, node.data, node.mujoco
        for geom in range(model.ngeom):
            body = int(model.geom_bodyid[geom])
            if ((0 < body < node.robot_bodies) or model.body_weldid[body] != 0
                    or model.geom_type[geom] != mj.mjtGeom.mjGEOM_BOX
                    or not (model.geom_contype[geom] or model.geom_conaffinity[geom])):
                continue
            rotation = data.geom_xmat[geom].reshape(3, 3)
            top = data.geom_xpos[geom, 2] + rotation[2, 2]*model.geom_size[geom, 2]
            if rotation[2, 2] >= math.cos(math.radians(.5)) and top > .03:
                name = mj.mj_id2name(model, mj.mjtObj.mjOBJ_GEOM, geom)
                if name:
                    self.support_candidates[name] = geom
        for body in range(2, node.model.nbody):
            name = node.mujoco.mj_id2name(node.model, node.mujoco.mjtObj.mjOBJ_BODY, body)
            geoms = np.flatnonzero(node.model.geom_bodyid == body)
            physical = any(node.model.geom_contype[g] or node.model.geom_conaffinity[g] for g in geoms)
            if not name or not physical:
                continue
            if body < node.robot_bodies:
                self.finger_candidates.append(name)
            else:
                joint = node.model.body_jntadr[body]
                if joint >= 0 and node.model.jnt_type[joint] == node.mujoco.mjtJoint.mjJNT_FREE:
                    self.object_candidates.append(name)
        self.reach_worker, self.reach_result = None, None
        self.reach_orientation = None
        self.camera_approach = None
        self.gripped_step, self.grip_lost_since = None, None
        self.gripper_feedback = {}
        self.payload_body, self.gripped_body, self.payload_confirmed = None, None, False
        self.custody, self.object_outcome, self.object_measurement = None, 'unassessed', {}
        self.released_support = None
        self.footprint_wait_since = None
        self.nav_guard_until, self.last_heartbeat = 0., -math.inf
        self.index, self.generation, self.task_id = 0, 0, ''
        self.events, self.event_path = [], None
        self.started, self.phase_started, self.settled_since = 0., 0., None
        digest = hashlib.sha256()
        world = node.get_parameter('world_xml').value
        if world:
            digest.update(Path(world).read_bytes())
        for key in ('geom_type', 'geom_size', 'geom_pos', 'geom_quat', 'geom_bodyid',
                    'geom_contype', 'geom_conaffinity', 'mesh_vert', 'mesh_face',
                    'mesh_pos', 'mesh_quat', 'flex_vert', 'flex_elem', 'flex_vertbodyid',
                    'hfield_data', 'body_pos', 'body_quat'):
            digest.update(np.ascontiguousarray(getattr(node.model, key)).tobytes())
        self.scene_id = digest.hexdigest()
        self.perception_estimates = {source: ObjectEstimates(source) for source in CAMERA_POSE_SOURCES}
        self.object_estimates = self.perception_estimates['aruco_pnp']
        self.perception_error='No camera object observations yet'
        node.create_subscription(String,'/robot_lab/object_estimates',self.receive_estimates,10)
        self.state = dict(state='idle', reason='', task_id='', step=0, total=0)
        self.client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        self.publisher = node.create_publisher(String, '/mobile_task/state', 10)
        node.create_subscription(String, '/mobile_task/command', self.receive, 1)
        node.create_subscription(String, '/mobile_task/heartbeat', self.heartbeat, 1)
        # During a task only Nav2's original output can command the base.
        # The mux output remains available for ordinary operator workflows.
        node.create_subscription(Twist, '/cmd_vel', self.navigation_velocity, 1)
        node.create_subscription(Twist, '/key_vel', self.intervention, 1)
        node.create_subscription(Twist, '/input_joy/cmd_vel', self.intervention, 1)
        node.create_subscription(PoseStamped, '/goal_pose', self.external_goal, 1)
        node.create_service(Trigger, '/mobile_task/stop', self.stop)
        node.create_timer(.1, self.tick, clock=Clock(clock_type=ClockType.SYSTEM_TIME))

    def estimate_identity(self):
        return dict(plant_id=self.arm.plant_id,source_sha256=self.arm.source_sha256,scene_id=self.scene_id)

    def receive_estimates(self,message):
        try:
            if len(message.data)>131072:raise ValueError('Camera estimates exceed message bound')
            record=json.loads(message.data)
            source=record.get('pose_source') if isinstance(record,dict) else None
            if source not in self.perception_estimates:raise ValueError('Unknown camera object source')
            self.perception_estimates[source].receive(record,self.estimate_identity(),float(self.node.data.time))
            self.perception_error=''
        except (ValueError,TypeError,KeyError) as exc:self.perception_error=str(exc)

    def object_bodies(self, step):
        model, mj = self.node.model, self.node.mujoco
        ids = [mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, step[key])
               for key in ('object', 'left_body', 'right_body')]
        obj, left, right = ids
        if obj < self.node.robot_bodies or not all(1 < b < self.node.robot_bodies for b in (left, right)):
            raise ValueError('Object must be a world body; fingers must be robot bodies')
        adr = model.body_jntadr[obj]
        if adr < 0 or model.jnt_type[adr] != mj.mjtJoint.mjJNT_FREE:
            raise ValueError('Object checkpoint requires an independently free physical object')
        # Require separate opposing subtrees; an ancestor cannot be its own opposing finger.
        def descendants(body):
            result = {body}
            for child in range(body+1, model.nbody):
                if model.body_parentid[child] in result:
                    result.add(child)
            return result
        sides = [descendants(left), descendants(right)]
        if sides[0] & sides[1]:
            raise ValueError('Opposing finger subtrees overlap')
        return obj, sides

    def measure_object(self, step):
        obj, sides = self.object_bodies(step)
        model, data, mj = self.node.model, self.node.data, self.node.mujoco
        support = self.support_candidates[step['support_geom']] if 'support_geom' in step else None
        forces, support_force = [0., 0.], 0.
        for index, contact in enumerate(data.contact[:data.ncon]):
            bodies = [int(model.geom_bodyid[g]) for g in contact.geom]
            if obj not in bodies:
                continue
            wrench = np.zeros(6)
            mj.mj_contactForce(model, data, index, wrench)
            force = float(abs(wrench[0]))
            other = bodies[1] if bodies[0] == obj else bodies[0]
            for side, members in enumerate(sides):
                if other in members:
                    forces[side] += force
            if other not in sides[0] | sides[1]:
                # Release needs support from the environment, not the robot palm/chassis.
                if support is not None:
                    if support in contact.geom:
                        support_force += force
                elif step.get('condition') != 'released' or other == 0 or other >= self.node.robot_bodies:
                    support_force += force
        velocity = np.zeros(6)
        mj.mj_objectVelocity(model, data, mj.mjtObj.mjOBJ_BODY, obj, velocity, 0)
        # Relative to the first finger's frame, so base/arm motion is not slip.
        reference = mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, step['left_body'])
        relative = data.xmat[reference].reshape(3, 3).T @ (data.xpos[obj]-data.xpos[reference])
        supported = support_force >= .1
        if supported and support is not None:
            supported = self._fits_support(support, self._payload_corners(obj))
        return dict(stamp=float(data.time), relative=relative.tolist(), left_force=forces[0],
                    right_force=forces[1], supported=supported, speed=float(np.linalg.norm(velocity[3:])))

    def _payload_corners(self, obj):
        model, data = self.node.model, self.node.data
        geoms = [geom for geom in range(model.ngeom)
                 if model.geom_bodyid[geom] == obj and (model.geom_contype[geom] or model.geom_conaffinity[geom])]
        if not geoms:
            raise ValueError('Selected payload has no collision geometry')
        return np.concatenate([geometry_corners(model, data, geom) for geom in geoms])

    def _fits_support(self, support, corners):
        model, data = self.node.model, self.node.data
        local = (corners-data.geom_xpos[support]) @ data.geom_xmat[support].reshape(3, 3)
        return bool(np.all(np.abs(local[:, :2]) <= model.geom_size[support, :2]+.001))

    def _held_lift_target(self, step):
        model, data, mj = self.node.model, self.node.data, self.node.mujoco
        obj, _ = self.object_bodies(step)
        keys = ('left_body', 'right_body')
        if (self.gripped_body != obj or self.gripped_step is None
                or any(step[key] != self.gripped_step[key] for key in keys)):
            raise ValueError('Held lift requires the same payload and pads as the measured close')
        contact = self.measure_object(self.gripped_step)
        if min(contact['left_force'], contact['right_force']) < .1:
            raise ValueError('Held lift requires measured opposing pad contact')
        lift = mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, 'joint_lift')
        if lift < 0 or data.xaxis[lift, 2] < .95:
            raise ValueError('Held lift requires the reviewed upward lift axis and a level base')
        pads = [mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, step[key]) for key in keys]
        return pad_midpoint(model, data, pads) + data.xaxis[lift] * step['offset'][2]

    def _support_target(self, step):
        """Solve for a pad midpoint using the actual grasp and support surface."""
        model, data, mj = self.node.model, self.node.data, self.node.mujoco
        obj, _ = self.object_bodies(step)
        support = self.support_candidates[step['support_geom']]
        pads = [mj.mj_name2id(model, mj.mjtObj.mjOBJ_BODY, step[key]) for key in ('left_body', 'right_body')]
        midpoint = pad_midpoint(model, data, pads)
        offset = np.asarray(step['offset'])
        if step.get('support_retreat'):
            if self.released_support != (obj, support) or self.payload_body is not None:
                raise ValueError('Support retreat requires a measured release on the selected support')
            return midpoint + offset
        if self.gripped_body != obj or not self.payload_confirmed:
            raise ValueError('Support placement requires a confirmed grasp of the selected object')
        keys = ('left_body', 'right_body')
        if {step[key] for key in keys} != {self.gripped_step[key] for key in keys}:
            raise ValueError('Support placement must use the pads that grasped the payload')
        observation = self.measure_object(self.gripped_step)
        if observation['supported'] or min(observation['left_force'], observation['right_force']) < .1:
            raise ValueError('Support placement needs fresh bilateral contact on the unsupported payload')
        corners = self._payload_corners(obj)
        rotation = data.geom_xmat[support].reshape(3, 3)
        surface = data.geom_xpos[support] + rotation[:, 2]*model.geom_size[support, 2]
        center = (corners.min(axis=0)+corners.max(axis=0))/2
        translation = surface - [center[0], center[1], corners[:, 2].min()] + offset
        translation[2] += .01  # Leave room for the reach endpoint tolerance before the measured release.
        if step.get('align_to_reach'):
            lift, telescope = [mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, name)
                               for name in ('joint_lift', 'joint_arm_l0')]
            if min(lift, telescope) < 0:
                raise ValueError('This source model has no reviewed telescope alignment axes')
            normal = np.cross(data.xaxis[lift], data.xaxis[telescope])
            horizontal = normal[:2]
            if float(horizontal @ horizontal) < .5:
                raise ValueError('Park on level ground before aligning with the telescope')
            lateral = horizontal * (float(normal @ translation) / float(horizontal @ horizontal))
            if np.linalg.norm(lateral) > .15:
                raise ValueError('The telescope cannot align within 15 cm of the requested place point')
            translation[:2] -= lateral
        if not self._fits_support(support, corners + translation):
            raise ValueError('Observed payload does not fit on the selected support at this offset')
        return midpoint + translation

    def active(self):
        return self.steps is not None

    def blocks_mux(self):
        return self.active() or self.pending or self.handle is not None or time.monotonic() < self.nav_guard_until

    def pose(self):
        p = self.node.data.xpos[self.mobile.base]
        rotation = self.node.data.xmat[self.mobile.base].reshape(3, 3)
        return [float(p[0]), float(p[1]), math.atan2(rotation[1, 0], rotation[0, 0])]

    def heartbeat(self, message):
        if message.data == self.task_id and self.active():
            self.last_heartbeat = time.monotonic()

    def intervention(self, _message):
        if self.active():
            self.cancel('Operator Drive/Space/joystick intervention')

    def external_goal(self, _message):
        if self.active():
            self.cancel('External RViz navigation goal intervention')

    def navigation_velocity(self, message):
        if (self.active() and self.state['state'] == 'navigating' and self.handle is not None
                and not self.pending and time.monotonic()-self.last_heartbeat < .8):
            self.mobile.receive(message, task_command=True)

    def receive(self, message):
        try:
            if len(message.data) > 2*1024*1024:
                raise ValueError('Task exceeds the 2 MB command bound.')
            request = json.loads(message.data)
            if not isinstance(request, dict) or request.get('plant_id') != self.arm.plant_id:
                return
            if request.get('operation') == 'cancel':
                self.cancel('Operator canceled task')
                return
            if request.get('operation') != 'run' or self.blocks_mux():
                raise ValueError('Stop the current task/navigation before starting another task.')
            if self.arm.fault or self.mobile.fault or self.mobile.moving() or self.mobile.manipulator_busy():
                raise ValueError('Wait for measured base/articulation to stop and clear plant faults.')
            task_id = request.get('task_id')
            if not isinstance(task_id, str) or not 1 <= len(task_id) <= 80:
                raise ValueError('A unique operator task ID is required.')
            self.custody, self.object_outcome, self.object_measurement = None, 'unassessed', {}
            self.gripper_feedback = {}
            self.released_support = None
            self.camera_approach = None
            steps = validate_task(request.get('task'), self.arm.source_sha256, self.scene_id,
                self.arm.channels, self.node.get_parameter('native_task').value == 'nav')
            for step in steps:
                if step['kind'] in ('object_check','reach_object','grip','stow_arm'):
                    self.object_bodies(step)
                if 'support_geom' in step and step['support_geom'] not in self.support_candidates:
                    raise ValueError('The selected support is unavailable in the running scene')
            if any(step['kind'] == 'navigate' for step in steps) and not self.client.server_is_ready():
                raise ValueError('The selected-world Nav2 action server is not ready.')
            directory = Path(os.environ.get('ROBOT_LAB_RUNTIME_ROOT', '/workspace/molar/robot_lab_runtime'))/'mobile-tasks'
            directory.mkdir(parents=True, exist_ok=True)
            if directory.stat().st_dev == Path('/').stat().st_dev:
                raise ValueError('Mobile task journals must live on the mounted SSD.')
            self.event_path = directory/(time.strftime('%Y%m%d-%H%M%S')+'-'+uuid.uuid4().hex+'.jsonl')
            self.event_path.touch(exist_ok=False)
            self.task_id, self.steps, self.events = task_id, steps, []
            self.generation += 1
            self.index, self.started, self.last_heartbeat = 0, time.monotonic(), time.monotonic()
            self.arm.hold('Mobile task owns articulation')
            self.enter('waiting_for_settle', 'Task accepted; waiting for measured stopped plant')
            self.record(task_document=request['task'])
        except (ValueError, TypeError, KeyError, OSError) as exc:
            if self.active():
                self.cancel(str(exc), failed=True)
            else:
                self.state.update(state='rejected', reason=str(exc))

    def enter(self, state, reason):
        self.state.update(state=state, reason=reason, task_id=self.task_id,
            step=self.index+1 if self.steps else self.index, total=len(self.steps) if self.steps else self.state.get('total', 0))
        self.phase_started, self.settled_since = time.monotonic(), None
        self.record()

    def record(self, **measurement):
        event = dict(self.state, sim_time=float(self.node.data.time), wall_time=time.time(),
            physical_pose=self.pose(), plant_id=self.arm.plant_id,
            source_sha256=self.arm.source_sha256, scene_id=self.scene_id, **measurement)
        self.events.append(event)
        if self.event_path:
            try:
                with self.event_path.open('a') as stream:
                    stream.write(json.dumps(event, allow_nan=False)+'\n')
            except (OSError, ValueError) as exc:
                self.event_path = None
                self.cancel('Task journal failed: '+str(exc), failed=True)

    def halt_base(self):
        self.mobile.command[:] = 0
        self.mobile.received = time.monotonic()
        # The original acceleration-limited controller stops the actual wheels.

    def cancel(self, reason, failed=False):
        self.reach_orientation = None
        self.camera_approach = None
        was_active = self.active()
        self.steps = None
        self.generation += 1
        self.halt_base()
        self.arm.hold(reason)
        if self.handle:
            try:
                self.handle.cancel_goal_async()
            except Exception as exc:
                reason += '; Nav2 cancel failed: '+str(exc)
        if was_active:
            self.enter('failed' if failed else 'interrupted', reason)

    def stop(self, _request, response):
        self.cancel('Stop mobile task requested')
        response.success, response.message = True, 'Base stop and arm hold requested; Nav2 cancellation is asynchronous.'
        return response

    def grasp_settling_mask(self):
        mask = np.zeros(len(self.arm.channels),dtype=bool)
        if not self.active() or self.gripped_step is None or self.gripped_body is None:
            return mask
        observation = self.measure_object(self.gripped_step)
        if min(observation['left_force'],observation['right_force']) < .1:
            return mask
        measured = self.arm.measured_controls()
        for index,channel in enumerate(self.arm.channels):
            if channel['name'] in ('grip','gripper') and self.arm.target[index]<=measured[index]+.001:
                mask[index] = True  # blocked by measured opposing object contacts
        return mask

    def camera_target(self, step, obj):
        """Reuse a verified approach observation through gripper occlusion."""
        source, name = step['pose_source'], step['object']
        estimates = self.perception_estimates[source]
        data = self.node.data
        now, identity = float(data.time), self.estimate_identity()
        key = (source, name, step['left_body'], step['right_body'])
        previous, self.camera_approach = self.camera_approach, None
        if not estimates.fresh(identity, now) or name in estimates.targets or not step.get('reuse_camera_on_occlusion'):
            target = estimates.get(name, identity, now)
            self.camera_approach = dict(key=key, index=self.index, stamp=estimates.stamp, target=target,
                                        xyz=data.xpos[obj].copy(), quat=data.xquat[obj].copy(), base_pose=self.pose())
            return target, None
        if previous is None or previous['key'] != key or previous['index'] + 1 != self.index:
            raise ValueError('The occluded pickup needs a matching camera approach in this task')
        age = now - previous['stamp']
        if not 0 <= age <= CAMERA_APPROACH_MAX_AGE_S:
            raise ValueError('The occluded pickup exceeded the camera approach observation window')
        base = self.pose()
        previous_base = previous['base_pose']
        angle = base[2] - previous_base[2]
        if (math.dist(base[:2], previous_base[:2]) > .01
                or abs(math.atan2(math.sin(angle), math.cos(angle))) > .02
                or self.mobile.moving()
                or math.dist(data.xpos[obj], previous['xyz']) > .005
                or abs(float(data.xquat[obj] @ previous['quat'])) < math.cos(math.radians(1.5))):
            raise ValueError('Base or object moved after the last visible camera approach')
        return previous['target'], age

    def begin_reach(self, step):
        source=step.get('pose_source','native_truth')
        if step.get('lift_held'):
            step = dict(step, target_xyz=self._held_lift_target(step).tolist(), keep_orientation=True)
        elif 'support_geom' in step:
            target = self._support_target(step)
            step = dict(step, target_xyz=target.tolist(), keep_orientation=True)
            self.record(support_geometry=step['support_geom'], pad_target_m=step['target_xyz'])
        elif source in CAMERA_POSE_SOURCES:
            obj,_=self.object_bodies(step);model=self.node.model;mj=self.node.mujoco
            if obj in (self.gripped_body,self.payload_body):
                raise ValueError('Camera object-relative targets require an unheld object; use an explicit carry/lift target')
            observed, reuse_age = self.camera_target(step, obj)
            geoms=[g for g in range(model.ngeom) if model.geom_bodyid[g]==obj
                   and (model.geom_contype[g] or model.geom_conaffinity[g])]
            if len(geoms) != 1:
                raise ValueError('Camera binding requires one physical collision geometry')
            geom, = geoms
            shape = observed.get('type')
            size = model.geom_size[geom]
            if shape == 'box' and model.geom_type[geom] == mj.mjtGeom.mjGEOM_BOX:
                dimensions = 2 * size
            elif shape == 'cylinder' and model.geom_type[geom] == mj.mjtGeom.mjGEOM_CYLINDER:
                dimensions = 2 * size[[0, 0, 1]]
            else:
                raise ValueError('Camera binding shape must match the selected source collision geometry')
            if not np.allclose(observed['size'], dimensions, rtol=0., atol=1e-6):
                raise ValueError('Camera binding dimensions must match the selected source collision geometry')
            from scipy.spatial.transform import Rotation
            rotation=Rotation.from_quat(np.asarray(observed['orientation_wxyz'])[[1,2,3,0]])
            step=copy.deepcopy(step)
            offset=rotation.apply(model.geom_pos[geom]) if source=='aruco_pnp' else np.zeros(3)
            step['target_xyz']=(np.asarray(observed['position'])+offset
                                +np.asarray(step.get('offset',[0.,0.,0.]))).tolist()
            self.record(perception_target=observed, pose_source=source,
                        camera_approach_reuse_age_s=reuse_age)
        self.reach_orientation = None
        if self.reach_worker is not None and self.reach_worker.is_alive():
            raise ValueError('Previous reach planner is still stopping; retry after its bounded deadline')
        from robot_lab_mujoco.native_mobile_reach import plan_reach
        snapshot = self.node.mujoco.MjData(self.node.model)
        self.node.mujoco.mj_copyData(snapshot,self.node.model,self.node.data)
        initial = self.arm.measured_controls().copy()
        measured = initial.copy()
        if self.payload_body is not None:
            for i,c in enumerate(self.arm.channels):
                if c['name'] in ('grip','gripper'):
                    initial[i] = self.arm.target[i]  # preserve actual motor compression target
        generation = self.generation
        self.reach_result = None
        node = SimpleNamespace(model=self.node.model,mujoco=self.node.mujoco)
        channels = [dict(c) for c in self.arm.channels]
        robot_bodies, robot_joints = self.node.robot_bodies, self.node.robot_joints
        excluded, payload = list(self.mobile.joints), self.gripped_body
        def work():
            try:
                result = plan_reach(node,snapshot,channels,initial,dict(step),robot_bodies,
                                    robot_joints,excluded,payload)
                result['start_measured'] = measured.tolist()
                self.reach_result = (generation,result,'')
            except Exception as exc:
                self.reach_result = (generation,None,type(exc).__name__+': '+str(exc))
        self.enter('planning_reach','Planning a bounded source-control reach on a private scene snapshot')
        self.reach_worker = threading.Thread(target=work,daemon=True)
        self.reach_worker.start()

    def begin_grip(self, step):
        indices = [i for i,c in enumerate(self.arm.channels) if c['name'] in ('grip','gripper')]
        if len(indices)!=1:
            raise ValueError('No unique reviewed source gripper control')
        if step['operation']=='open':
            self.gripped_body, self.custody, self.payload_confirmed, self.gripped_step = None, None, False, None
        self.grip_index = indices[0]
        channel = self.arm.channels[self.grip_index]
        closing = step['operation'] == 'close'
        self.grip_limit = channel['limits'][0 if closing else 1]
        self.grip_requested = self.grip_limit
        self.grip_weak_since = None
        self.grip_load_n = self.grip_capture_load(step) if closing else 0.
        self.arm.task_gripper_index = self.grip_index
        self.arm.task_gripper_metered = closing
        self.arm.target = self.arm.target.copy()
        self.arm.target[self.grip_index] = self.grip_requested
        self.arm.status = self.arm.GRIPPER_TASK_STATUS
        self.grip_since = None
        self.enter('gripping','Waiting for measured source gripper opening/contact')

    def grip_capture_load(self, step):
        """Opposing pad load per side for twice the gravity load at nominal friction."""
        obj, (left, right) = self.object_bodies(step)
        model = self.node.model
        friction = min((float(model.geom_friction[geom, 0]) for geom in range(model.ngeom)
                        if model.geom_bodyid[geom] in left | right
                        and (model.geom_contype[geom] or model.geom_conaffinity[geom])), default=0.)
        if friction <= 0.:
            return None
        weight = float(model.body_subtreemass[obj] * np.linalg.norm(model.opt.gravity))
        return max(.1, weight / friction)

    def retain_grip(self, step, observation):
        if step['operation'] != 'close' or self.grip_load_n is None:
            return
        load = min(observation['left_force'], observation['right_force'])
        if load >= self.grip_load_n:
            self.grip_weak_since = None
            if self.grip_requested == self.grip_limit:
                # Keep the current compressive motor reference. Resetting to
                # the measured position would unload the contact.
                self.grip_requested = float(self.arm.commanded[self.grip_index])
                self.arm.target[self.grip_index] = self.grip_requested
                self.record(grip_capture_load_n=self.grip_load_n, grasp_hold_reference=self.grip_requested,
                            object_observation=observation)
        elif self.grip_requested != self.grip_limit:
            if self.grip_weak_since is None:
                self.grip_weak_since = observation['stamp']
            elif observation['stamp'] - self.grip_weak_since >= .25:
                self.grip_requested = self.grip_limit
                self.arm.target[self.grip_index] = self.grip_requested
                self.grip_since = None

    def record_navigation_footprint(self):
        sensors = self.node.sensors
        gate = sensors.footprint_receipts
        self.record(navigation_footprint=dict(
            geometry_time=self.mobile.footprint_time if math.isfinite(self.mobile.footprint_time) else None,
            generation=gate.generation if math.isfinite(gate.generation) else None,
            payload=self.mobile.footprint_payload,
            points=self.mobile.footprint_points,
            receipts={name: stamp for name, (stamp, _) in gate.received.items()},
            rejected=dict(gate.rejected),
            geometry_error=self.mobile.footprint_error,
            scan_robot_returns=getattr(sensors, 'scan_robot_returns', None),
        ))

    def begin_navigation(self, step):
        if self.payload_body is not None and not self.payload_confirmed:
            self.cancel('A measured grasp checkpoint is required before transport.',failed=True)
            return
        if not self.mobile.payload_footprint_ready():
            self.cancel('Wait for fresh measured payload footprint before navigation.', failed=True)
            return
        if not self.mobile.stowed():
            self.cancel('Retract the arm before the next navigation step.', failed=True)
            return
        goal = NavigateToPose.Goal()
        nanoseconds = round(float(self.node.data.time)*1e9)
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = TimeMessage(sec=nanoseconds//10**9, nanosec=nanoseconds%10**9)
        x, y, yaw = step['pose']
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        goal.pose.pose.orientation.z, goal.pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        generation = self.generation
        self.pending = True
        self.footprint_wait_since = None
        self.enter('navigating', 'Nav2 goal requested; arm held and retracted')
        if self.payload_body is not None:
            self.record_navigation_footprint()
        try:
            future = self.client.send_goal_async(goal)
            future.add_done_callback(lambda future: self.accepted(future, generation))
        except Exception as exc:
            self.pending = False
            self.cancel('Nav2 goal request failed: '+str(exc), failed=True)

    def waiting_for_navigation_footprint(self, now):
        if self.mobile.payload_footprint_ready():
            if self.footprint_wait_since is not None:
                self.footprint_wait_since = None
                self.state['reason'] = 'Both costmaps acknowledged the current payload outline'
                self.record_navigation_footprint()
            return False

        self.halt_base()
        sim_time = float(self.node.data.time)
        if self.footprint_wait_since is None:
            self.footprint_wait_since = (sim_time, now)
            self.state['reason'] = 'Base paused while both costmaps acknowledge the current payload outline'
            self.record_navigation_footprint()
        sim_start, wall_start = self.footprint_wait_since
        if not self.mobile.payload_geometry_ready() or sim_time - sim_start >= 2.5 or now - wall_start >= 3.:
            self.record_navigation_footprint()
            self.cancel('Measured payload footprint unavailable/stale', failed=True)
        return True

    def accepted(self, future, generation):
        self.pending = False
        try:
            handle = future.result()
            if not handle.accepted:
                if self.active() and generation == self.generation:
                    self.cancel('Nav2 rejected goal', failed=True)
                return
            self.handle = handle
            handle.get_result_async().add_done_callback(lambda future: self.navigation_result(future, handle, generation))
            if not self.active() or generation != self.generation:
                handle.cancel_goal_async()
        except Exception as exc:
            self.cancel('Nav2 response failed: '+str(exc), failed=True)

    def navigation_result(self, future, handle, generation):
        if self.handle is handle:
            self.handle = None
        self.nav_guard_until = time.monotonic()+.5
        self.halt_base()
        if not self.active() or generation != self.generation:
            return
        try:
            status = future.result().status
            self.record(nav2_result=int(status))
            if status != GoalStatus.STATUS_SUCCEEDED:
                self.cancel('Nav2 task ended with status '+str(status), failed=True)
                return
            self.enter('navigation_settle', 'Nav2 succeeded; checking physical pose and stopped base')
        except Exception as exc:
            self.cancel('Nav2 result failed: '+str(exc), failed=True)

    def settled(self):
        stopped = (not self.mobile.moving() and not self.mobile.manipulator_busy()
            and np.all(np.abs(self.arm.measured_rates()) <= .05*np.asarray([c['max_rate'] for c in self.arm.channels])))
        if not stopped:
            self.settled_since = None
        elif self.settled_since is None:
            self.settled_since = self.node.data.time
        return stopped and self.node.data.time-self.settled_since >= 1.

    def advance(self):
        self.reach_orientation = None
        self.record(step_result='measured_step_reached')
        self.index += 1
        if self.index == len(self.steps):
            self.steps = None
            self.halt_base()
            self.enter('measured_steps_reached', 'Measured steps reached; object outcome: '+self.object_outcome)
        else:
            self.enter('waiting_for_settle', 'Waiting for measured stopped plant before next step')

    def tick(self):
        if self.active():
            now = time.monotonic()
            if now-self.last_heartbeat > .8:
                self.cancel('Task operator heartbeat lost')
            elif self.arm.fault or self.mobile.fault or not np.all(np.isfinite(self.node.data.qpos)):
                self.cancel('Native plant fault/non-finite state', failed=True)
            elif now-self.started > 1800 or now-self.phase_started > (600 if self.state['state'] in ('navigating', 'articulating') else 60):
                self.cancel('Task/step wall-clock deadline exceeded', failed=True)
            elif self.state['state'] == 'navigating':
                self.waiting_for_navigation_footprint(now)  # Nav2 owns motion for this phase
            elif self.state['state'] == 'navigation_settle' and self.waiting_for_navigation_footprint(now):
                self.settled_since = None
            else:
                step = self.steps[self.index]
                phase = self.state['state']
                if phase == 'waiting_for_settle':
                    self.halt_base()
                    if self.settled() and now >= self.nav_guard_until:
                        if step['kind'] == 'navigate':
                            if self.mobile.payload_footprint_ready():
                                self.begin_navigation(step)
                            else:
                                self.state['reason'] = 'Waiting for measured grasp and fresh footprint receipts from both costmaps'
                        elif step['kind'] in ('reach_object','grip','stow_arm'):
                            try:
                                self.begin_reach(step) if step['kind'] in ('reach_object','stow_arm') else self.begin_grip(step)
                            except (ValueError,TypeError,KeyError) as exc:
                                self.cancel(str(exc),failed=True)
                        elif step['kind'] == 'object_check':
                            self.object_gate = ObjectCustody()
                            if step['condition'] == 'released':
                                self.custody = None
                            self.enter('checking_object', 'Waiting for sustained measured contact/support and low slip')
                        else:
                            self.sequence_id = self.task_id+'.'+str(self.index)
                            try:
                                self.arm.start_sequence(dict(source_sha256=self.arm.source_sha256,
                                    sequence_id=self.sequence_id, waypoints=step['waypoints']))
                                self.enter('articulating', 'Replaying source-matched taught configurations with stopped base')
                            except (ValueError, TypeError, KeyError) as exc:
                                self.cancel(str(exc), failed=True)
                elif phase == 'planning_reach':
                    self.halt_base()
                    if self.reach_result is not None:
                        generation, result, error = self.reach_result
                        self.reach_result = None
                        if generation != self.generation or error:
                            self.cancel(error or 'Reach planning generation changed',failed=True)
                        else:
                            obj,_ = self.object_bodies(step)
                            span = np.array([c['limits'][1]-c['limits'][0] for c in self.arm.channels])
                            drift = np.abs(self.arm.measured_controls()-result['start_measured'])
                            if (self.mobile.moving() or np.any(drift>np.maximum(.002,.01*span))
                                    or np.linalg.norm(self.node.data.xpos[obj]-result['object_position'])>.01
                                    or abs(float(np.dot(self.node.data.xquat[obj],result['object_quaternion']))) < .999):
                                self.cancel('Robot/object moved during reach planning; request a fresh task',failed=True)
                            else:
                                self.sequence_id = self.task_id+'.'+str(self.index)
                                try:
                                    self.record(reach_plan=result)
                                    self.arm.start_sequence(dict(source_sha256=self.arm.source_sha256,
                                        sequence_id=self.sequence_id,waypoints=result['waypoints']))
                                    if result.get('target_orientation_wxyz') is not None:
                                        self.reach_orientation=(self.node.mujoco.mj_name2id(self.node.model,
                                            self.node.mujoco.mjtObj.mjOBJ_BODY,step['left_body']),
                                            np.asarray(result['target_orientation_wxyz']))
                                    self.enter('articulating','Executing collision-inspected source-control reach ('+
                                               result['planner']['algorithm']+')'+
                                               ('; IK attempt '+str(result['planner']['selected_ik_attempt']+1)
                                                if len(result['planner'].get('ik_attempts',[]))>1 else ''))
                                except (ValueError,TypeError,KeyError) as exc:
                                    self.cancel(str(exc),failed=True)
                elif phase == 'gripping':
                    self.halt_base()
                    observation = self.measure_object(step)
                    self.object_measurement = observation
                    control = self.grip_index
                    rate = abs(self.arm.measured_rates()[control])
                    interrupted = (self.arm.status != self.arm.GRIPPER_TASK_STATUS
                                   or abs(self.arm.target[control] - self.grip_requested) > 1e-5)
                    if not interrupted and not self.mobile.moving():
                        self.retain_grip(step, observation)
                    self.gripper_feedback = dict(requested=float(self.grip_requested),
                        target=float(self.arm.target[control]), command=float(self.arm.commanded[control]),
                        measured=float(self.arm.measured_controls()[control]), rate=float(rate),
                        articulation_status=self.arm.status, operation=step['operation'],
                        source_limit=float(self.grip_limit), capture_load_n=self.grip_load_n)
                    if step['operation']=='close':
                        # The pads can both touch while the close command is
                        # still ramping. Transfer ownership after source
                        # compression has actually reached its hold command.
                        required = self.grip_load_n if self.grip_requested != self.grip_limit else .1
                        ready = (min(observation['left_force'], observation['right_force']) >= required
                                 and abs(self.arm.commanded[control] - self.grip_requested) < 1e-5
                                 and rate <= .005)
                    else:
                        ready = (abs(self.arm.measured_controls()[control]-self.arm.target[control])<=.002
                                 and rate<=.005
                                 and max(observation['left_force'],observation['right_force'])<.1)
                    if interrupted:
                        self.record(object_observation=observation, gripper_feedback=self.gripper_feedback)
                        self.cancel('Gripper controller interrupted: '+self.arm.status,failed=True)
                    elif self.mobile.moving():
                        self.cancel('Base moved during gripper operation',failed=True)
                    elif not ready:
                        self.grip_since = None
                    elif self.grip_since is None:
                        self.grip_since = self.node.data.time
                    elif self.node.data.time-self.grip_since>=.5:
                        if step['operation']=='close':
                            self.payload_body = self.gripped_body = self.object_bodies(step)[0]
                            self.gripped_step, self.grip_lost_since = dict(step), None
                            self.payload_confirmed = False
                        self.arm.status = 'holding target; inspect measured joint feedback'
                        self.record(gripper_operation=step['operation'], object_observation=observation,
                                    grip_command=float(self.arm.commanded[control]),
                                    grip_target=float(self.arm.target[control]), grip_rate=rate)
                        self.advance()
                elif phase == 'checking_object':
                    self.halt_base()
                    measurement = self.measure_object(step)
                    self.object_measurement = measurement
                    if self.object_gate.observe(**measurement, released=step['condition']=='released'):
                        self.payload_body = (self.object_bodies(step)[0] if step['condition']=='grasped' else None)
                        self.gripped_body = self.payload_body
                        self.gripped_step = dict(step) if self.payload_body is not None else None
                        self.payload_confirmed = step['condition']=='grasped'
                        self.object_outcome = step['condition']
                        if self.object_outcome == 'released' and 'support_geom' in step:
                            self.released_support = (self.object_bodies(step)[0], self.support_candidates[step['support_geom']])
                        self.record(object_observation=measurement, object_condition=self.object_outcome,
                                    support_geometry=step.get('support_geom'))
                        self.custody = (dict(step=step, relative=measurement['relative'], lost_since=None)
                                        if step['condition']=='grasped' else None)
                        self.advance()
                elif phase == 'navigation_settle':
                    pose, goal = self.pose(), step['pose']
                    error = math.dist(pose[:2], goal[:2])
                    yaw_error = abs(math.atan2(math.sin(pose[2]-goal[2]), math.cos(pose[2]-goal[2])))
                    if self.settled():
                        self.record(position_error_m=error, heading_error_rad=yaw_error)
                        if error <= .15 and yaw_error <= math.radians(5):
                            self.advance()
                        else:
                            self.cancel('Nav2 result differs from physical map pose by >0.15 m / 5 degrees', failed=True)
                elif phase == 'articulating':
                    feedback = self.arm.sequence_state
                    orientation_guard=getattr(self,'reach_orientation',None)
                    orientation_error=(2*np.arccos(np.clip(abs(np.dot(self.node.data.xquat[orientation_guard[0]],
                        orientation_guard[1])),0.,1.)) if orientation_guard is not None else 0.)
                    if orientation_error>.08 and (step.get('keep_orientation')
                            or feedback.get('state')=='measured_waypoints_reached'):
                        self.cancel('Measured pad orientation left the held reach envelope',failed=True)
                    elif self.mobile.moving() or feedback.get('sequence_id') != self.sequence_id:
                        self.cancel('Articulation ownership/base movement changed', failed=True)
                    elif feedback['state'] == 'measured_waypoints_reached':
                        self.advance()
                    elif feedback['state'] != 'executing':
                        self.cancel('Articulation interrupted: '+feedback.get('reason', ''), failed=True)
        if (self.active() and self.gripped_step is not None and self.gripped_body is not None
                and self.steps[self.index]['kind'] in ('reach_object','stow_arm')):
            observation = self.measure_object(self.gripped_step)
            if min(observation['left_force'],observation['right_force'])>=.1:
                self.grip_lost_since = None
            elif self.grip_lost_since is None:
                self.grip_lost_since = observation['stamp']
            elif observation['stamp']-self.grip_lost_since>=.25:
                self.object_measurement = observation
                self.record(object_observation=observation, object_condition='grip_lost')
                self.gripped_body, self.payload_confirmed = None, False
                self.cancel('Opposing object contacts lost during generated reach',failed=True)
        if (self.active() and self.custody is not None
                and self.steps[self.index]['kind'] == 'navigate'):
            observed = self.measure_object(self.custody['step'])
            self.object_measurement = observed
            lost = (min(observed['left_force'], observed['right_force']) < .1 or observed['supported']
                    or math.dist(observed['relative'], self.custody['relative']) > .01)
            if not lost:
                self.custody['lost_since'] = None
            elif self.custody['lost_since'] is None:
                self.custody['lost_since'] = observed['stamp']
            elif observed['stamp']-self.custody['lost_since'] >= .25:
                self.gripped_body, self.payload_confirmed = None, False
                self.object_outcome = 'custody_lost'
                self.record(object_observation=observed, object_condition=self.object_outcome)
                self.cancel('Measured object support/contact/slip changed during carry', failed=True)
        identity = self.estimate_identity()
        sim_time = float(self.node.data.time)
        self.publisher.publish(String(data=json.dumps(dict(self.state,
            plant_id=self.arm.plant_id, source_sha256=self.arm.source_sha256, scene_id=self.scene_id,
            physical_pose=self.pose(), active=self.active(), nav_cancel_pending=bool(self.pending or self.handle),
            navigation_available=self.node.get_parameter('native_task').value == 'nav' and self.client.server_is_ready(),
            object_candidates=self.object_candidates, finger_candidates=self.finger_candidates,
            support_candidates=sorted(self.support_candidates),
            perception_objects=(list(self.object_estimates.targets)
                if self.object_estimates.fresh(identity, sim_time) else []),
            perception_error=self.perception_error,
            perception_errors={source:store.reason for source,store in self.perception_estimates.items()},
            perception_sources={source:list(store.targets) for source,store in self.perception_estimates.items()
                if store.fresh(identity, sim_time)},
            payload_name=(self.node.mujoco.mj_id2name(self.node.model, self.node.mujoco.mjtObj.mjOBJ_BODY, self.payload_body)
                          if self.payload_body is not None else ''),
            costmap_footprint_consumers=sorted(self.node.sensors.footprint_receipts.received),
            payload_body=self.payload_body, payload_confirmed=self.payload_confirmed, payload_footprint_ready=self.mobile.payload_footprint_ready(),
            journal=str(self.event_path) if self.event_path else '', object_outcome=self.object_outcome, object_measurement=self.object_measurement,
            gripper_feedback=self.gripper_feedback,
            qualification='implemented candidate; physical task validation pending'))))
