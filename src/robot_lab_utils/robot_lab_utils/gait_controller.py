#!/usr/bin/env python3
"""Bounded source-geometry gait targets; joint PD stays inside the plant."""
import json
import math
from pathlib import Path
import time
import uuid
import numpy as np
import rclpy
from rclpy.clock import Clock,ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped,Twist,PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock as ClockMessage
from sensor_msgs.msg import JointState
from action_msgs.srv import CancelGoal
from action_msgs.msg import GoalStatusArray
from std_msgs.msg import Float64MultiArray,String
from tf2_ros import TransformBroadcaster
from robot_lab_utils.gait_model import load_model


class GaitController(Node):
    def __init__(self):
        super().__init__('source_gait_controller')
        for key,value in dict(description_file='',gait_config='',blend_seated_start=False,control_allowed=True,navigation_enabled=False,
                              session_directory='',task='gait',goal_world_to_map='[0.0,0.0,0.0]').items():self.declare_parameter(key,value)
        self.model=load_model(Path(self.get_parameter('description_file').value).read_text(),self.get_parameter('gait_config').value)
        self.cfg=self.model.config;self.robot_id=self.model.robot_id;self.session_id=uuid.uuid4().hex
        from robot_lab_utils.gait_terrain import TerrainAdaptation
        self.terrain_model=TerrainAdaptation([leg['id'] for leg in self.model.legs],self.cfg.get('terrain_relief_m',.02))
        self.terrain_stance = None
        self.recovery_stance = None
        self.stance_status = 'idle'
        self.stance_trim = {}
        self.blend_seated_start = self.get_parameter('blend_seated_start').value
        self.entry_targets = None
        self.entry_elapsed = 0.
        self.terrain_enabled=False;self.terrain_sample=None;self.terrain_at=-math.inf
        self.terrain_error=''
        self.slip_observation=None;self.slip_at=-math.inf
        self.support_loss_since=None
        from robot_lab_utils.gait_recovery import SlipRecovery
        self.recovery=SlipRecovery()
        self.enabled=False;self.stand_requested=False;self.reason='Source stance held; walking disarmed'
        self.input_owner='manual'
        self.spine_phase,self.spine_freq=0.,1.
        self.operator='';self.hb_at=self.joints_at=self.pose_at=self.contacts_at=self.clock_at=self.cmd_at=-math.inf
        self.sim_time=self.last_sim=None;self.joints=None;self.pose=None;self.contacts=None
        self.joint_stamp=self.body_stamp=self.contact_stamp=self.engine_stamp=None
        self.reset_barrier=-math.inf
        self.targets=self.model.initial.copy();self.phase=0.;self.command=np.zeros(3);self.filtered=np.zeros(3)
        self.gait=self.cfg['default_gait'];self.max_ik_error=None if self.cfg.get('kind')=='serpentine' else 0.;self.planned={};self.samples=0;self.last_state=0.
        self.rolling_valid=False;self.rolling_at=-math.inf
        self.rolling_pose_uncertain=False;self.localization_at=-math.inf
        self.rolling_missing_bound=0.;self.localization_missing_bound=0.;self.localization_sim_stamp=None
        self.localization_debug=None
        self.navigation_motion_active=self.cfg.get('kind')!='serpentine';self.navigation_goal=None;self.navigation_terminal=None
        self.goal_world_to_map=json.loads(self.get_parameter('goal_world_to_map').value)
        if len(self.goal_world_to_map)!=3 or not all(map(math.isfinite,self.goal_world_to_map)):
            raise ValueError('Finite configured world-to-map pose required')
        self.target_pub=self.create_publisher(Float64MultiArray,'/gait/joint_targets',10)
        self.state_pub=self.create_publisher(String,'/gait/state',10);self.tf=TransformBroadcaster(self)
        self.create_subscription(JointState,'/joint_states',self.observe_joints,10)
        self.create_subscription(Odometry,'/odom/ground_truth',self.observe_body,10)
        self.create_subscription(String,'/gait/contacts',self.observe_contacts,10)
        self.create_subscription(String,'/gait/terrain',self.observe_terrain,10)
        self.create_subscription(String,'/gait/odometry_state',self.observe_slip,10)
        self.create_subscription(ClockMessage,'/clock',self.observe_clock,qos_profile_sensor_data)
        self.create_subscription(Twist,'/key_vel',self.manual_drive,10)
        self.create_subscription(Twist,'/gait/cmd_vel',self.nav_drive,10)
        self.nav_cancel=self.create_client(CancelGoal,'/gait/navigate_to_pose/_action/cancel_goal')
        self.create_subscription(String,'/gait/command',self.operation,10)
        self.create_subscription(String,'/gait/operator_heartbeat',self.heartbeat,10)
        if self.cfg.get('kind')=='serpentine':
            self.create_subscription(String,'/gait/odometry_state',self.observe_rolling,10)
            self.create_subscription(PoseWithCovarianceStamped,'/gait/amcl_pose',self.observe_localization,10)
            self.create_subscription(GoalStatusArray,'/gait/navigate_to_pose/_action/status',self.observe_navigation_status,10)
        self.steady=Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(.02,self.tick,clock=self.steady)

    def observe_rolling(self,msg):
        try:
            data=json.loads(msg.data)
            self.rolling_missing_bound=float(data.get('missing_travel_bound_m',0.))
            if data.get('measurement_valid',data.get('valid')) is True:
                self.rolling_valid=True;self.rolling_at=time.monotonic()
            if data.get('reset_required'):
                self.rolling_valid=False
            self.rolling_pose_uncertain=bool(data.get('pose_uncertainty_exceeded'))
            # A short dropped encoder sample does not reset the last actual
            # good observation. Its age and cumulative missing-travel bound
            # still stop navigation when pose becomes unknown.
        except (ValueError,TypeError,AttributeError):self.rolling_valid=False

    def observe_localization(self,msg):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        p,q=msg.pose.pose.position,msg.pose.pose.orientation
        variance=[msg.pose.covariance[i] for i in (0,7,35)]
        accepted=(msg.header.frame_id=='map' and self.sim_time is not None and abs(stamp-self.sim_time)<.5
                and all(map(math.isfinite,[p.x,p.y,q.x,q.y,q.z,q.w,*variance]))
                and abs(sum(v*v for v in (q.x,q.y,q.z,q.w))-1)<.01
                and 0<=variance[0]<=.01 and 0<=variance[1]<=.01 and 0<=variance[2]<=.04)
        self.localization_debug=dict(frame=msg.header.frame_id,stamp=stamp,sim_time=self.sim_time,
            variances=[v if math.isfinite(v) else None for v in variance],accepted=bool(accepted))
        if accepted:
            self.localization_at=time.monotonic()
            self.localization_sim_stamp=stamp;self.localization_missing_bound=self.rolling_missing_bound

    def rolling_navigation_ready(self):
        now=time.monotonic()
        # A current exteroceptive AMCL correction can recover map pose after
        # short encoder gaps. It never substitutes for fresh velocity/contact
        # observations, and it never changes the relative odometry frame.
        correction_current=(self.sim_time is not None and self.localization_sim_stamp is not None
            and 0<=self.sim_time-self.localization_sim_stamp<=3.
            and now-self.localization_at<5.
            and -1e-9<=self.rolling_missing_bound-self.localization_missing_bound<=.05+1e-9)
        return (self.rolling_valid and now-self.rolling_at<.6
                and (not self.rolling_pose_uncertain or correction_current))

    def observe_clock(self,msg):
        value=msg.clock.sec+msg.clock.nanosec*1e-9
        if self.sim_time is not None and value<self.sim_time:
            self.stop('Clock reset; re-arm from fresh measured stance');self.joints_at=self.pose_at=self.contacts_at=-math.inf
            self.joint_stamp=self.body_stamp=self.contact_stamp=self.engine_stamp=None
            self.reset_barrier=value
            self.terrain_sample=None;self.terrain_at=-math.inf;self.terrain_model.last_stamp=None
            self.slip_observation=None;self.slip_at=-math.inf
            self.support_loss_since=None
        if self.sim_time is None or value>self.sim_time:self.clock_at=time.monotonic()
        self.sim_time=value

    def observe_navigation_status(self,msg):
        if not msg.status_list:return
        current=max(msg.status_list,key=lambda s:(s.goal_info.stamp.sec,s.goal_info.stamp.nanosec))
        identity=bytes(current.goal_info.goal_id.uuid).hex()
        if current.status in (1,2,3):
            self.navigation_goal=identity;self.navigation_motion_active=current.status in (1,2)
        elif current.status in (4,5,6) and self.navigation_terminal!=identity:
            self.navigation_terminal=identity;self.navigation_motion_active=False
            self.command[:]=0.;self.filtered[:]=0.;self.cmd_at=-math.inf
            if self.enabled and self.input_owner=='navigation':self.reason='Native goal terminal; current snake shape held'
            # A zero-rate goal must hold the wave's current shape. Shrinking
            # its amplitude to zero would straighten the whole body and move
            # its head after Nav2 had already reported arrival.

    def observe_joints(self,msg):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if not self.matching_stamp(stamp,self.joint_stamp):return
        if len(msg.name)!=len(msg.position):return
        positions=dict(zip(msg.name,msg.position))
        if not all(name in positions and math.isfinite(positions[name]) for name in self.model.names):return
        self.joints=np.array([positions[name] for name in self.model.names]);self.joints_at=time.monotonic();self.samples+=1;self.joint_stamp=stamp

    def observe_body(self,msg):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if msg.header.frame_id!='odom' or not self.matching_stamp(stamp,self.body_stamp):return
        p,q=msg.pose.pose.position,msg.pose.pose.orientation
        if not all(math.isfinite(getattr(p,k)) for k in 'xyz') or not all(math.isfinite(getattr(q,k)) for k in 'xyzw'):return
        if abs(sum(getattr(q,k)**2 for k in 'xyzw')-1.)>.05:return
        self.pose=msg;self.pose_at=time.monotonic();self.body_stamp=stamp
        # This explicitly truth-based visualization does not qualify an
        # independent legged odometry/SLAM source.
        transform=TransformStamped();transform.header=msg.header
        transform.child_frame_id='base_link'
        transform.transform.translation.x=p.x;transform.transform.translation.y=p.y;transform.transform.translation.z=p.z
        transform.transform.rotation=q;self.tf.sendTransform(transform)

    def observe_contacts(self,msg):
        try:
            if len(msg.data)>16000:return
            data=json.loads(msg.data);forces=data['normal_forces_N']
            stamp=float(data['clock_time']);engine_stamp=float(data['sim_time'])
            if not self.matching_stamp(stamp,self.contact_stamp) or not math.isfinite(engine_stamp):return
            if set(forces)!={leg['id'] for leg in self.model.legs}|{'body'}:return
            if not all(math.isfinite(v) and v>=0 for v in forces.values()):return
            if self.engine_stamp is not None and engine_stamp<self.engine_stamp:
                self.stop('Physical reset observed; source stance held until explicit re-arm')
                self.targets=self.model.initial.copy();self.reset_barrier=stamp
                self.joints_at=self.pose_at=-math.inf
            self.contacts=data;self.contacts_at=time.monotonic();self.contact_stamp=stamp;self.engine_stamp=engine_stamp
        except (ValueError,KeyError,TypeError):return

    def observe_terrain(self,msg):
        try:
            data=json.loads(msg.data)
            if data.get('error'):self.terrain_sample=None;self.terrain_error=str(data['error']);return
            stamp=float(data['clock_time'])
            if self.matching_stamp(stamp,self.terrain_sample['clock_time'] if self.terrain_sample else None):
                self.terrain_sample=data;self.terrain_at=time.monotonic();self.terrain_error=''
        except (ValueError,KeyError,TypeError):self.terrain_sample=None

    def observe_slip(self,msg):
        try:
            data=json.loads(msg.data)
            if 'slip_suspected' in data and self.sim_time is not None and abs(float(data['clock_time'])-self.sim_time)<.4:
                self.slip_observation=data;self.slip_at=time.monotonic()
        except (ValueError,KeyError,TypeError):pass

    def matching_stamp(self,stamp,previous):
        return (self.sim_time is not None and math.isfinite(stamp)
                and -1.<=stamp-self.sim_time<=.2 and stamp>=self.reset_barrier
                and (previous is None or stamp>previous))

    def fresh(self):
        now=time.monotonic()
        return max(now-self.joints_at,now-self.pose_at,now-self.contacts_at,now-self.clock_at)<.6

    def heartbeat(self,msg):
        try:
            if len(msg.data)>4096:return
            data=json.loads(msg.data);operator=data['operator_id']
            if data['session_id']!=self.session_id or not isinstance(operator,str) or not 1<=len(operator)<=80:return
            if self.operator and operator!=self.operator and time.monotonic()-self.hb_at<.8:return
            if operator!=self.operator:self.stop('Operator changed; input neutral')
            self.operator,self.hb_at=operator,time.monotonic()
        except (ValueError,KeyError,TypeError):return

    def stop(self,reason):
        was_active=self.enabled or self.input_owner=='navigation'
        self.enabled=False;self.command[:]=0.;self.filtered[:]=0.;self.cmd_at=-math.inf
        self.stand_requested=False
        self.stance_trim.clear()
        self.entry_targets = None
        self.stance_status = 'stopped' if self.terrain_stance is not None else 'idle'
        self.terrain_stance = None
        self.recovery_stance = None
        self.reason=reason
        self.input_owner='manual'
        if (was_active or reason.startswith('Operator')) and self.get_parameter('navigation_enabled').value and self.nav_cancel.service_is_ready():
            self.nav_cancel.call_async(CancelGoal.Request())
        # Hold the last valid motor targets: never teleport feet to home or
        # advance another gait phase on Stop/loss. Physics remains free.

    def drive(self,msg):
        if not self.enabled:return
        values=np.array([msg.linear.x,msg.linear.y,msg.angular.z])
        if self.cfg.get('kind')=='serpentine' and abs(msg.linear.y)>1e-9:
            self.stop('The passive-wheel snake cannot strafe');return
        if not np.isfinite(values).all() or abs(msg.linear.z)+abs(msg.angular.x)+abs(msg.angular.y)>1e-9:
            self.stop('Invalid gait velocity');return
        self.command=np.clip(values,[-self.cfg['max_speed'],-self.cfg['max_speed'],-self.cfg['max_yaw']],
                             [self.cfg['max_speed'],self.cfg['max_speed'],self.cfg['max_yaw']])
        self.cmd_at=time.monotonic()

    def manual_drive(self,msg):
        if self.input_owner=='navigation':
            if all(math.isfinite(v) and abs(v)<1e-9 for v in (msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z)):
                return  # Neutral GUI input never steals an autonomous lease; explicit Stop does.
            self.stop('Manual input canceled gait navigation; re-arm before walking')
        self.drive(msg)

    def nav_drive(self,msg):
        if self.input_owner=='navigation' and self.navigation_motion_active:self.drive(msg)

    def operation(self,msg):
        try:
            if len(msg.data)>4096:raise ValueError('Command too long')
            data=json.loads(msg.data)
            if data.get('session_id')!=self.session_id:return
            op=data['op']
            if op=='stop':
                active = self.enabled or self.stand_requested or self.terrain_stance is not None
                reason = 'Operator Stop. Current joint targets held' if active else self.reason
                self.stop(reason);return
            if not self.get_parameter('control_allowed').value:raise ValueError('Display is stance-only; choose Gait mode')
            if data.get('operator_id')!=self.operator or time.monotonic()-self.hb_at>.8:raise ValueError('Live operator lease required')
            if not self.fresh():raise ValueError('Fresh actual joints, body, contacts and clock required')
            if op=='arm':
                if self.terrain_stance is not None or self.stand_requested or (self.enabled and self.recovery.active):
                    raise ValueError('Wait for the stationary foot adjustment before arming')
                if self.terrain_enabled:
                    if not self.terrain_sample or time.monotonic()-self.terrain_at>.5:raise ValueError('Fresh terrain rays required before terrain gait Arm')
                    self.terrain_model.last_stamp=None
                    self.terrain_model.step(self.terrain_sample,self.sim_time)
                if (self.cfg.get('kind')=='serpentine' and self.get_parameter('navigation_enabled').value
                        and not self.rolling_navigation_ready()):
                    raise ValueError('Navigation needs fresh consistent rolling odometry; relaunch after lost pose uncertainty')
                if self.contacts['normal_forces_N']['body']>2.:raise ValueError('Body is supported by an obstacle/floor; recover the stance first')
                supports=sum(self.contacts['normal_forces_N'][leg['id']]>.2 for leg in self.model.legs)
                if self.cfg.get('kind')=='serpentine':
                    # Passive wheels: on PyBullet's rigid contacts about 4 of 20 wheels carry the whole snake
                    # (MuJoCo spreads it over all 20), so half the wheels refused Arm at rest (2026-12-08).
                    # Require three loaded wheels carrying nearly all of the measured weight instead.
                    wheels=sum(self.contacts['normal_forces_N'][leg['id']] for leg in self.model.legs)
                    total=wheels+self.contacts['normal_forces_N']['body']
                    if supports<3 or wheels<.9*total:raise ValueError('Insufficient measured wheel support')
                elif supports<len(self.model.legs)//2:raise ValueError('Insufficient measured foot support')
                self.stance_status = 'idle'
                self._begin_terrain_entry()
                self.enabled=True;self.command[:]=0.;self.filtered[:]=0.;self.cmd_at=-math.inf
                self.support_loss_since=None;self.recovery.reset()
                self.input_owner='navigation' if self.get_parameter('navigation_enabled').value else 'manual'
                self.reason='Walking armed; no travel until Drive input'
            elif op=='terrain':
                if type(data.get('enabled')) is not bool or self.cfg.get('kind')=='serpentine':raise ValueError('Terrain adaptation requires a source multi-leg gait and boolean enabled')
                self.stop('Terrain mode changed; explicitly re-arm')
                self.terrain_enabled=data['enabled'];self.terrain_model.last_stamp=None
                self.support_loss_since=None
            elif op=='gait':
                allowed={'serpenoid'} if self.cfg.get('kind')=='serpentine' else {'ripple','wave',self.cfg['default_gait']}
                if data['gait'] not in allowed:raise ValueError('This source has no matching schedule')
                phase,spine_phase,spine_freq=[float(data.get(key,default)) for key,default in
                    [('phase',self.phase),('spine_phase',self.spine_phase),('spine_freq',self.spine_freq)]]
                if not all(math.isfinite(v) for v in (phase,spine_phase,spine_freq)) or not 0<=phase<=1 or not 0<=spine_phase<=1 or not .1<=spine_freq<=3:
                    raise ValueError('Cycle/spine phase must be 0–1; spine frequency multiplier 0.1–3')
                self.stop('Gait changed; re-arm explicitly');self.gait=data['gait']
                self.phase,self.spine_phase,self.spine_freq=phase,spine_phase,spine_freq
            elif op == 'seat_feet':
                from robot_lab_utils.gait_terrain import TerrainStance
                if self.enabled or self.stand_requested or self.terrain_stance is not None:
                    raise ValueError('Stop motion before adjusting foot support')
                if not self.terrain_enabled or not self.terrain_sample or time.monotonic() - self.terrain_at > .5:
                    raise ValueError('Enable terrain mode and wait for fresh foot observations')
                if np.max(np.abs(self.targets - self.model.initial)) > 1e-4:
                    raise ValueError('Return to the source stance before adjusting foot support')
                self.terrain_stance = TerrainStance(self.terrain_model.names, self.terrain_model.maximum, self.sim_time)
                self.stance_status = 'adjusting'
                self.reason = 'Adjusting unloaded feet with walking disarmed'
            elif op=='stand':
                self.stop('Source stance requested; bounded joint motion')
                self.stand_requested=True
            else:raise ValueError('Unknown gait operation')
        except (ValueError,KeyError,TypeError) as exc:self.reason='Rejected: '+str(exc)

    def _begin_terrain_entry(self):
        if self.blend_seated_start and self.robot_id == 'lab_centipede' and self.terrain_enabled:
            self.entry_targets = self.targets.copy()
            self.entry_elapsed = 0.
            self.planned = {leg['id']: True for leg in self.model.legs}
            self.stance_trim.clear()

    def tick(self):
        now=time.monotonic();ready=self.fresh()
        dt=0. if self.last_sim is None or self.sim_time is None else max(0.,min(.04,self.sim_time-self.last_sim))
        self.last_sim=self.sim_time
        if self.enabled and (not ready or now-self.hb_at>.8):self.stop('Observation/clock/operator loss; gait halted')
        terrain=None
        slip_clear = False
        if self.enabled and self.terrain_enabled:
            try:
                if self.terrain_sample is None or now-self.terrain_at>.5:raise ValueError(self.terrain_error or 'Terrain observations lost; explicit re-arm required')
                if (self.slip_observation and now-self.slip_at<.5 and self.slip_observation['slip_suspected']
                        and self.slip_observation.get('slip_duration_s',0.)>.08):raise ValueError('Measured contact-kinematic slip persisted for 80 ms; terrain gait halted')
                supports=sum(force>.2 for name,force in self.contacts['normal_forces_N'].items() if name!='body')
                if supports<max(2,len(self.model.legs)//3):
                    self.support_loss_since=self.sim_time if self.support_loss_since is None else self.support_loss_since
                    if self.sim_time-self.support_loss_since>.08:raise ValueError('Insufficient actual terrain foot support for 80 ms')
                else:self.support_loss_since=None
                if not self.recovery.active:
                    terrain = self.terrain_model.step(self.terrain_sample, self.sim_time)
                    if self.robot_id == 'lab_centipede':
                        from robot_lab_utils.gait_terrain import balance_stance
                        balance_stance(terrain, self.stance_trim, self.planned,
                                       self.contacts['normal_forces_N'], dt, self.terrain_model.maximum)
            except (ValueError,KeyError,TypeError) as exc:
                # Slip/support loss pauses into a bounded stance recovery; missing
                # observations and exhausted budgets still stop.
                recoverable=str(exc).startswith(('Measured contact-kinematic slip','Insufficient actual terrain foot support'))
                if recoverable and self.recovery.fault(str(exc),self.sim_time)=='recover':
                    self.stance_trim.clear()
                    self.filtered[:]=0.;self.reason='Recovering stance after: '+str(exc)
                else:self.stop(str(exc)+('; recovery budget exhausted' if recoverable else ''))
            if self.enabled and self.recovery.active:
                supports=sum(force>.2 for name,force in self.contacts['normal_forces_N'].items() if name!='body')
                slip_clear=not (self.slip_observation and now-self.slip_at<.5 and self.slip_observation['slip_suspected'])
                stance = float(np.max(np.abs(self.model.initial - self.targets))) < 1e-3
                # A flat stance can leave several feet in the air on relief.
                # Only after returning to nominal, allow vertical adjustment
                # during the existing pause. No reset of the recovery budget.
                if (self.recovery_stance is None and stance and slip_clear and
                        3 <= supports < len(self.model.legs) // 2 and
                        self.sim_time - self.recovery.active['since'] >= 1.):
                    from robot_lab_utils.gait_terrain import TerrainStance
                    self.recovery_stance = TerrainStance(
                        self.terrain_model.names, self.terrain_model.maximum, self.sim_time)
                if self.recovery_stance is not None:
                    stance = self.recovery_stance.supported_since is not None
                outcome=self.recovery.tick(self.sim_time,stance,supports>=len(self.model.legs)//2,slip_clear)
                if outcome == 'resumed':
                    if self.recovery_stance is not None:
                        self.terrain_model.offsets = {k: -v for k, v in self.recovery_stance.drop.items()}
                        self.recovery_stance = None
                    self._begin_terrain_entry()
                    self.reason='Recovered stance; walking resumes at half speed'
                elif outcome=='timeout':self.stop('Stance recovery did not regain support within 10 s; explicit re-arm required')
        if (self.enabled and self.input_owner=='navigation' and self.cfg.get('kind')=='serpentine'
                and not self.rolling_navigation_ready()):
            self.stop('Rolling odometry inconsistent/stale; navigation interrupted')
        tilt=None
        if self.pose:
            q=self.pose.pose.pose.orientation
            roll=math.atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y))
            pitch=math.asin(max(-1.,min(1.,2*(q.w*q.y-q.z*q.x))));tilt=max(abs(roll),abs(pitch))
            if self.enabled and (tilt>.65 or self.contacts['normal_forces_N']['body']>3.):self.stop('Measured tilt/body contact interrupted gait')
        if self.terrain_stance is not None:
            try:
                if not ready or now - self.hb_at > .8 or now - self.terrain_at > .5:
                    raise ValueError('Lost feedback or operator during foot adjustment')
                if tilt is None or not math.isfinite(tilt) or tilt > .65:
                    raise ValueError('Unsafe body tilt during foot adjustment')
                self.targets, seated = self.terrain_stance.step(
                    self.model, self.targets, self.terrain_sample, self.contacts['normal_forces_N'], self.sim_time)
                if seated:
                    self.terrain_model.offsets = {k: -v for k, v in self.terrain_stance.drop.items()}
                    self.terrain_stance = None
                    self.stance_status = 'settled'
                    self.reason = 'Foot support settled. Walking remains disarmed'
            except (ValueError, KeyError, TypeError) as exc:
                self.stop('Foot adjustment stopped: ' + str(exc))
        if self.stand_requested and ready:
            step=self.model.velocity*dt
            self.targets+=np.clip(self.model.initial-self.targets,-step,step)
            if np.max(np.abs(self.model.initial-self.targets))<1e-6:self.stand_requested=False
        if self.enabled and self.recovery.active and ready and dt>0:
            # Paused: no gait phase or commanded body motion.
            if self.recovery_stance is None:
                step=self.model.velocity*dt
                self.targets+=np.clip(self.model.initial-self.targets,-step,step)
            elif slip_clear:
                try:
                    self.targets, _ = self.recovery_stance.step(
                        self.model, self.targets, self.terrain_sample, self.contacts['normal_forces_N'], self.sim_time)
                except (ValueError, KeyError, TypeError) as exc:
                    self.stop('Foot support recovery stopped: ' + str(exc))
        elif self.enabled:
            wanted=(self.command if now-self.cmd_at<.35 else np.zeros(3))*self.recovery.speed_scale(self.sim_time or 0.)
            if self.cfg.get('kind')=='serpentine' and np.linalg.norm(wanted)<1e-9:
                self.filtered[:]=0.
            else:self.filtered+=np.clip(wanted-self.filtered,-np.array([.06,.06,.25])*dt,np.array([.06,.06,.25])*dt)
            if np.linalg.norm(self.filtered)>.001 and dt>0:
                self.phase=(self.phase+dt/self.cfg['cycle_s']*(self.spine_freq*self.model.phase_rate(self.filtered) if self.cfg.get('kind')=='serpentine' else 1.))%1.
                options = {'terrain': terrain} if self.terrain_enabled else {}
                if self.entry_targets is not None:
                    # Only consume the ramp while walking. Arm, a paused
                    # clock and recovery waits must not skip the first step.
                    self.entry_elapsed += dt
                    fraction = min(1., self.entry_elapsed / (.5*self.cfg['cycle_s']))
                    options.update(start_from=self.entry_targets, start_fraction=fraction)
                    if fraction == 1.:
                        self.entry_targets = None
                candidate,error,self.planned=self.model.targets(self.phase,self.filtered,self.targets,self.gait,
                    spine_phase=self.spine_phase,spine_freq=self.spine_freq,**options)
                self.max_ik_error=error
                if error is not None and error>.003:self.stop('Foot IK error exceeds 3 mm; gait halted')
                else:
                    step=self.model.velocity*dt
                    self.targets=np.clip(self.targets+np.clip(candidate-self.targets,-step,step),self.model.lower,self.model.upper)
        message=Float64MultiArray();message.data=self.targets.tolist();self.target_pub.publish(message)
        if now-self.last_state>.1:
            self.last_state=now;p=self.pose.pose.pose.position if self.pose else None
            state=dict(schema_version=1,session_id=self.session_id,robot_id=self.robot_id,enabled=self.enabled,ready=ready,
                       control_allowed=self.get_parameter('control_allowed').value,reason=self.reason,gait=self.gait,
                       input_owner=self.input_owner,
                       task=self.get_parameter('task').value,directory=self.get_parameter('session_directory').value,
                       operator_id=self.operator,operator_fresh=now-self.hb_at<.8,physical_legs=self.cfg.get('physical_leg_count',len(self.model.legs)),
                       motion_kind=self.cfg.get('kind','multi_leg'),available_schedules=['serpenoid'] if self.cfg.get('kind')=='serpentine' else list(dict.fromkeys([self.cfg['default_gait'],'ripple','wave'])),
                       actuated_joints=len(self.model.names),joint_samples=self.samples,sim_time=self.sim_time,
                       drive_forward_yaw_rad=float(self.cfg['forward_yaw']),
                       goal_world_to_map=self.goal_world_to_map,
                       drive_orientation_joints=self.model.names if self.cfg.get('kind')=='serpentine' else [],
                       rolling_localization_observation=self.localization_debug,
                       position=dict(x=p.x,y=p.y,z=p.z) if p else None,tilt_rad=tilt,
                       actual_contacts=self.contacts,planned_stance=self.planned,max_ik_error_m=self.max_ik_error,
                       commanded_body_velocity=self.filtered.tolist(),joint_targets=self.targets.tolist(),
                       phase=self.phase,spine_phase=self.spine_phase,spine_freq=self.spine_freq,
                       terrain_stance="recovering" if self.recovery_stance is not None else self.stance_status,
                       terrain_enabled=self.terrain_enabled,terrain_observation=self.terrain_sample,
                       terrain_error=self.terrain_error,
                       terrain_wall_age_s=now-self.terrain_at if math.isfinite(self.terrain_at) else None,
                       terrain_stance_trim=self.stance_trim,terrain_entry_active=self.entry_targets is not None,
                       terrain_offsets=self.terrain_model.offsets,support_fraction=sum(force>.2 for name,force in self.contacts['normal_forces_N'].items() if name!='body')/max(1,len(self.model.legs)) if self.contacts else None,
                       terrain_support_loss_since=self.support_loss_since,
                       slip_recovery=self.recovery.state(self.sim_time or 0.),
                       kinematic_slip=self.slip_observation,
                       observer='Simulator body pose for visualization/tilt only; legged odometry uses independent IMU, measured contacts and joints',
                       scope='Experimental authored gait and bounded in-step PD on exact configured geometry; physical missions pending')
            self.state_pub.publish(String(data=json.dumps(state,allow_nan=False)))


def main(args=None):
    from robot_lab_utils.process_lifetime import exit_with_parent
    exit_with_parent();rclpy.init(args=args);node=GaitController()
    try:rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
