"""Actual per-FCU group commands with operator/member/geometry guards."""
import json
import math
from pathlib import Path
import time
import uuid
import threading
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from geometry_msgs.msg import PoseStamped,Twist
from nav_msgs.msg import Odometry
from robot_lab_utils.aerial_planning import StaticScene
from .aerial_swarm_model import around_columns, clear_anchor, slot_order, slots, velocities
from .aerial_swarm_route import FormationRoute, plan_route


class AerialSwarmController(Node):
    def __init__(self,session):
        super().__init__('aerial_swarm_coordinator')
        self.session=session;self.scene=StaticScene(session['source_world'])
        self.operator='';self.hb_at=-math.inf;self.mode='idle';self.targets=[];self.command=(0.,0.,0.,0.)
        self.command_at=-math.inf;self.anchor=None;self.order=None;self.spacing=3.;self.reason='Connected neutral; explicit checks and Takeoff required'
        self.members={}
        self.member_lost={};self.member_lost_at={}
        # Replan policy: a lost member leaves the group; its last pose stays a no-fly column.
        self.loss_policy='stop';self.lost_columns={}
        self.last_status=0.;self.last_output={};self.pending=[]
        self.generation=0
        self.takeoff_targets=[]
        self.route_plan=None;self.route_mission=None;self.route_job=None
        self.route_phase='idle';self.route_token=threading.Event()
        self.route_worker=ThreadPoolExecutor(max_workers=1,thread_name_prefix='aerial-route')
        self.formation_errors=[];self.altitude_errors=[]
        self.pub=self.create_publisher(String,'/aerial_swarm/state',10)
        self.lease=self.create_publisher(String,'/aerial_swarm/vehicle_lease',10)
        self.create_subscription(String,'/aerial_swarm/command',self.operation,10)
        self.create_subscription(String,'/aerial_swarm/operator_heartbeat',self.heartbeat,10)
        self.create_subscription(Twist,'/aerial_swarm/key_vel',self.drive,10)
        for item in session['members']:
            row=dict(item,status=None,status_at=-math.inf,pose=None,pose_at=-math.inf,pose_stamp=None,
                     speed=None,truth=None,truth_at=-math.inf,result=None)
            prefix=item['namespace'];self.members[item['id']]=row
            row['velocity_pub']=self.create_publisher(Twist,prefix+'/key_vel',10)
            row['goal_pub']=self.create_publisher(PoseStamped,prefix+'/px4/goal',10)
            row['request_pub']=self.create_publisher(String,prefix+'/command_request',10)
            self.create_subscription(String,prefix+'/command_reply',lambda msg,m=row:self.observe_reply(m,msg),10)
            self.create_subscription(String,prefix+'/px4/status',lambda msg,m=row:self.observe_status(m,msg),10)
            self.create_subscription(Odometry,prefix+'/px4/odometry',lambda msg,m=row:self.observe_pose(m,msg),10)
            self.create_subscription(Odometry,prefix+'/px4/odometry_truth',lambda msg,m=row:self.observe_truth(m,msg),10)
        self.events=(Path(session['directory'])/'events.jsonl').open('a',buffering=1);self.event_bytes=0
        self.create_timer(.1,self.tick)

    def event(self,kind,**data):
        row=json.dumps(dict(event=kind,wall=time.time(),**data),allow_nan=False)+'\n'
        if self.event_bytes+len(row)<8*1024**2:self.events.write(row);self.event_bytes+=len(row)

    def observe_status(self,member,msg):
        try:
            data=json.loads(msg.data)
            if 'phase' in data:member['status'],member['status_at']=data,time.monotonic()
        except (ValueError,TypeError):pass

    def observe_pose(self,member,msg):
        if msg.header.frame_id!='map' or msg.child_frame_id!=member['namespace'].strip('/')+'/base_link':return
        p=msg.pose.pose.position;q=msg.pose.pose.orientation
        values=[p.x,p.y,p.z,q.x,q.y,q.z,q.w]
        if not np.isfinite(values).all():return
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        previous=member.get('pose_stamp')
        if previous is not None and stamp<=previous:
            return
        member['speed']=(math.dist(member['pose'],values[:3])/(stamp-previous)
                         if previous is not None and 0<stamp-previous<=.5 and member['pose'] is not None else None)
        if member['speed'] is not None and not math.isfinite(member['speed']):member['speed']=None
        member['pose_stamp']=stamp
        member['pose']=[p.x,p.y,p.z];member['yaw']=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        member['pose_at']=time.monotonic()

    def observe_truth(self,member,msg):
        p=msg.pose.pose.position
        if msg.header.frame_id=='map' and np.isfinite([p.x,p.y,p.z]).all():
            member['truth'],member['truth_at']=[p.x,p.y,p.z],time.monotonic()

    def fresh(self,row):
        return (time.monotonic()-row['status_at']<2.0 and time.monotonic()-row['pose_at']<1.5
                and row['status'] and row['status'].get('position_ready'))

    def heartbeat(self,msg):
        try:
            data=json.loads(msg.data);operator=data['operator_id']
            if data['session_id']!=self.session['session_id'] or not isinstance(operator,str) or not 1<=len(operator)<=80:return
            if self.operator and operator!=self.operator and time.monotonic()-self.hb_at<2.0:return
            if operator!=self.operator:self.hold('Operator changed; neutral ownership')
            self.operator,self.hb_at=operator,time.monotonic()
        except (ValueError,KeyError,TypeError):pass

    def service(self,member,op):
        if len(self.pending)>=16:raise ValueError('Wait for outstanding aerial service replies')
        request=uuid.uuid4().hex
        member['request_pub'].publish(String(data=json.dumps(dict(session_id=self.session['session_id'],
            operator_id=self.operator,generation=self.generation,request_id=request,op=op))))
        self.pending.append(dict(member=member['id'],op=op,request_id=request,generation=self.generation,started=time.monotonic()))
        self.event('service_requested',member=member['id'],operation=op)

    def observe_reply(self,member,msg):
        try:
            data=json.loads(msg.data)
            request=next((p for p in self.pending if p['request_id']==data['request_id'] and p['member']==member['id']),None)
            if request is None:return
            self.pending.remove(request)
            if data['generation']!=self.generation:return
            member['result']=dict(operation=request['op'],accepted=bool(data['accepted']),message=data['message'])
            for key in ('landed_estimate_samples','maximum_estimated_speed_m_s','expected_height_reference','applied_height_reference'):
                if key in data:member['result'][key]=data[key]
            if request['op']=='check' and data['accepted']:
                member['result'].update(check_position=data.get('check_position'),checked_at=time.monotonic())
            self.event('service_result',member=member['id'],**member['result'])
            if request['op']=='takeoff' and not data['accepted']:
                targets=list(self.takeoff_targets)
                self.hold('Group takeoff rejected; accepted peers aborted/landed: '+data['message'])
                for name in targets:self.service(self.members[name],'land')
        except (ValueError,KeyError,TypeError):pass

    def hold(self,reason,invalidate=True):
        if invalidate:
            self.generation+=1
            self.pending.clear()
            if hasattr(self,'route_token'):self.route_token.set()
            if getattr(self,'route_phase','idle') in ('planning','planned','executing'):
                self.route_phase='canceled';self.route_plan=None
            if getattr(self,'route_mission',None):self.route_mission.cancel(reason)
        self.mode='idle';self.command=(0.,0.,0.,0.);self.reason=reason
        for member in self.members.values():
            member['velocity_pub'].publish(Twist())
            if member['status'] and member['status']['phase'] in ('flying','ascending'):
                try:self.service(member,'hold')
                except ValueError:pass

    def operation(self,msg):
        try:
            if len(msg.data)>4096:raise ValueError('Aerial group command too large')
            data=json.loads(msg.data)
            if data.get('session_id')!=self.session['session_id']:return
            op=data['op']
            if op=='stop':self.hold('Operator group Hold');return
            if data.get('operator_id')!=self.operator or time.monotonic()-self.hb_at>2.0:
                raise ValueError('Connect a live aerial operator')
            names=data.get('targets',[])
            if not names or len(set(names))!=len(names) or any(n not in self.members for n in names):raise ValueError('Choose distinct actual FCU member ids')
            members=[self.members[name] for name in names]
            if op=='plan_route':
                if any(not self.fresh(m) or m['status']['phase']!='flying' for m in members):
                    raise ValueError('Plan a formation route with 2–4 fresh airborne members')
                if self.route_job is not None:
                    raise ValueError('Wait for the previous bounded route planner to stop')
                self.hold('Planning formation route; vehicles Hold until explicit Execute')
                self.route_mission=None
                token=self.route_token=threading.Event()
                generation=self.generation
                positions={m['id']:list(m['pose']) for m in members}
                origins={m['id']:list(m['origin']) for m in members}
                anchors,spacing=data['anchors'],float(data.get('spacing',3.))
                self.route_phase='planning'
                future=self.route_worker.submit(plan_route,self.scene,positions,origins,anchors,spacing,token.is_set)
                self.route_job=(future,generation,list(names))
            elif op=='execute_route':
                plan=self.route_plan
                if self.route_phase!='planned' or plan is None or set(names)!=set(plan['targets']):
                    raise ValueError('Plan a route for exactly these members before Execute')
                if any(not self.fresh(m) or m['status']['phase']!='flying' or math.dist(m['pose'],plan['starts'][m['id']])>.25 for m in members):
                    raise ValueError('Member feedback/airborne state/start changed; explicitly plan again')
                self.hold('Explicit formation route execution')
                self.route_plan=plan;self.route_phase='executing'
                self.route_mission=FormationRoute(plan,time.monotonic())
                self.mode='route';self.targets=plan['targets'];self.spacing=plan['spacing'];self.order=plan['order'];self.anchor=self.route_mission.anchor
            elif op in ('check','takeoff','land','hold'):
                if op=='takeoff':
                    for member in members:
                        checked=member.get('result') or {}
                        if (not self.fresh(member) or not member['status'].get('takeoff_ready')
                                or checked.get('operation')!='check' or not checked.get('accepted')
                                or not checked.get('check_position') or time.monotonic()-checked.get('checked_at',-math.inf)>30.
                                or math.dist(member['pose'],checked['check_position'])>.04):
                            raise ValueError('Every selected FCU needs a fresh clear result at its current stable landed pose; check again')
                    self.takeoff_targets=names
                if op!='check':self.hold('Explicit '+op+' requested',invalidate=op!='takeoff')
                if op=='takeoff' and any(not self.fresh(m) for m in members):raise ValueError('Fresh member FCU position required')
                for member in members:self.service(member,op)
            elif op in ('manual','formation','rendezvous','dispersion','flocking'):
                if any(not self.fresh(m) or m['status']['phase']!='flying' for m in members):
                    raise ValueError('All selected members must be fresh and airborne before group movement; retry after feedback returns')
                if op!='manual' and len(members)<2:raise ValueError('Swarm mode requires at least two airborne vehicles')
                spacing=float(data.get('spacing',3.))
                anchor=[float(data[k]) for k in ('x','y','z')] if all(k in data for k in ('x','y','z')) else None
                if op=='formation' and anchor is None:anchor=np.mean([m['pose'] for m in members],axis=0).tolist()
                if op!='manual':velocities(op,{m['id']:m['pose'] for m in members},spacing,anchor)
                policy=data.get('loss_policy','stop')
                if policy not in ('stop','replan'):raise ValueError('Loss policy must be stop or replan')
                self.hold('New group mode starts neutral')
                self.mode=op;self.targets=names;self.command_at=-math.inf
                self.loss_policy=policy if op!='manual' else 'stop'
                for name in names:self.lost_columns.pop(name,None)
                self.spacing,self.anchor=spacing,anchor
                self.order=slot_order({m['id']:m['pose'] for m in members})
                self.reason=op+' active; physical separation/mission qualification pending'
            else:raise ValueError('Unsupported aerial group operation')
        except (ValueError,KeyError,TypeError) as exc:
            self.reason=str(exc);self.event('rejected',reason=str(exc))

    def drive(self,msg):
        if self.mode!='manual':return
        values=[msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.z]
        if not np.isfinite(values).all():self.hold('Invalid group velocity');return
        self.command=tuple(max(-cap,min(cap,v)) for v,cap in zip(values,[.4,.4,.25,.2]));self.command_at=time.monotonic()

    def tick(self):
        now=time.monotonic();operator_fresh=now-self.hb_at<.8
        self._route_tick(now,operator_fresh)
        if operator_fresh:
            self.lease.publish(String(data=json.dumps(dict(session_id=self.session['session_id'],operator_id=self.operator,generation=self.generation))))
        elif self.mode!='idle':self.hold('Aerial operator heartbeat lost; workers request Land')
        for request in list(self.pending):
            if now-request['started']>(25. if request['op']=='check' else 10.):
                row=dict(operation=request['op'],accepted=False,message='Actual worker reply timed out')
                self.members[request['member']]['result']=row;self.pending.remove(request)
                self.event('service_result',member=request['member'],**row)
        if self.mode!='idle':
            members=[self.members[n] for n in self.targets]
            lost=[m for m in members if not self.fresh(m) or m['status']['phase']!='flying']
            remaining=[m for m in members if m not in lost]
            if (lost and self.loss_policy=='replan' and self.mode in ('formation','rendezvous','dispersion','flocking')
                    and len(remaining)>=2):
                for m in lost:
                    self.member_lost[m['id']]=True;self.member_lost_at[m['id']]=now
                    self.lost_columns[m['id']]=list(m['pose'])
                    self.event('member_lost_replanned',member=m['id'],namespace=m['namespace'],
                        remaining=[r['id'] for r in remaining],last_pose=list(m['pose']),
                        phase=m['status'].get('phase') if m['status'] else None)
                    if self.fresh(m) and m['status'].get('phase')=='flying':
                        self.service(m,'land')
                self.targets=[r['id'] for r in remaining]
                self.reason='Continuing without '+', '.join(m['id'] for m in lost)+' (replan policy)'
                members,lost=remaining,[]
                self.order=slot_order({m['id']:m['pose'] for m in members})
                if self.mode=='formation':self._clear_formation(members,now)
            if self.mode=='idle':pass
            elif lost:
                for m in lost:
                    if not self.member_lost.get(m['id']):
                        self.member_lost[m['id']]=True;self.member_lost_at[m['id']]=now
                        self.event('member_lost',member=m['id'],namespace=m['namespace'],
                            phase=m['status'].get('phase') if m['status'] else None,
                            pose_age=now-m['pose_at'] if m['pose_at']>-math.inf else None,
                            status_age=now-m['status_at'] if m['status_at']>-math.inf else None)
                        self.reason='Member loss: '+m['id']+' feedback/airborne state lost'
                self.hold('Member feedback/airborne state lost')
            else:
                # Clear previously logged member-loss when all members return fresh.
                newly_back=[m for m in members if self.member_lost.get(m['id'])]
                for m in newly_back:
                    self.member_lost[m['id']]=False
                    self.event('member_returned',member=m['id'],namespace=m['namespace'],
                        recovered_at=now-lost_at if (lost_at:=self.member_lost_at.get(m['id']))>-math.inf else None)
                commands=None
                if self.mode!='manual':
                    try:commands=velocities('formation' if self.mode=='route' else self.mode,{m['id']:m['pose'] for m in members},self.spacing,self.anchor,maximum=.2,order=self.order)
                    except ValueError as exc:self.hold(str(exc))
                for member in members if self.mode!='idle' else []:
                    if self.mode=='manual':
                        vx,vy,vz,wz=self.command if now-self.command_at<.35 else (0.,0.,0.,0.)
                        yaw=member['yaw'];world=np.array([vx*math.cos(yaw)-vy*math.sin(yaw),vx*math.sin(yaw)+vy*math.cos(yaw),vz])
                    else:world=around_columns(member['pose'],commands[member['id']],
                        [c for name,c in self.lost_columns.items() if name not in self.targets]);wz=0.
                    delta=np.clip(world*.5,-.25,.25);target=np.asarray(member['pose'])+delta
                    target[2]=max(member['origin'][2]+.5,min(member['origin'][2]+10.,target[2]))
                    try:clear=self.scene.segment(member['pose'],target,.8,now+.04,lambda:False)
                    except TimeoutError:clear=False
                    for other in self.members.values():
                        if other is member:continue
                        column=self.lost_columns.get(other['id'])
                        if column is not None and other['id'] not in self.targets:
                            # Replanned-around loss: keep clear of its last horizontal position.
                            if math.hypot(target[0]-column[0],target[1]-column[1])<2.5:clear=False
                            continue
                        if not self.fresh(other) or math.dist(target,other['pose'])<2.:
                            clear=False
                    if not clear:
                        member['velocity_pub'].publish(Twist());self.reason='Holding: source collision corridor or peer separation'
                        continue
                    if self.mode=='manual':
                        output=Twist();output.linear.x=vx;output.linear.y=vy;output.linear.z=vz;output.angular.z=wz
                        member['velocity_pub'].publish(output)
                    else:
                        # Preserve PX4's integrated position hold. Replacing
                        # its target with a measured-pose lookahead each tick
                        # discarded accumulated error and caused altitude droop.
                        yaw=member['yaw'];output=Twist()
                        output.linear.x=float(world[0]*math.cos(yaw)+world[1]*math.sin(yaw))
                        output.linear.y=float(-world[0]*math.sin(yaw)+world[1]*math.cos(yaw))
                        output.linear.z=float(world[2])
                        # Bounded altitude-drift trim: nudge the vertical velocity
                        # toward the formation height from the FCU's own odometry
                        # (never simulator truth). PX4's integrated hold stays
                        # primary; this only trims persistent barometric
                        # height-reference drift between ticks.
                        if self.mode in ('formation','route') and self.anchor is not None:
                            target_z=float(self.anchor[2])
                            z_err=target_z-float(member['pose'][2])
                            if abs(z_err)>.05:
                                trim=float(np.clip(.25*z_err,-.05,.05))
                                output.linear.z=float(np.clip(output.linear.z+trim,-.25,.25))
                                member['last_altitude_trim_m_s']=trim
                        member['velocity_pub'].publish(output)
                        if self.mode=='formation' and self.anchor is not None and member['truth'] is not None and now-member['truth_at']<.6:
                            target=slots(self.anchor,self.order,self.spacing)[member['id']]
                            actual=np.asarray(member['truth'],dtype=float)
                            formation_error=float(np.linalg.norm(actual-target))
                            altitude_error=float(abs(actual[2]-target[2]))
                            self.formation_errors.append((now,member['id'],formation_error))
                            self.altitude_errors.append((now,member['id'],altitude_error))
                            if len(self.formation_errors)>2000:self.formation_errors.pop(0)
                            if len(self.altitude_errors)>2000:self.altitude_errors.pop(0)
                            self.event('formation_sample',member=member['id'],mode=self.mode,
                                formation_error_m=formation_error,altitude_error_m=altitude_error,
                                altitude_trim_m_s=member.get('last_altitude_trim_m_s',0.),
                                target_world=target.tolist(),actual_world=actual.tolist(),
                                observer='Independent Gazebo body pose; absolute world formation slot')
        if now-self.last_status>.2:
            self.last_status=now
            rows=[dict(id=m['id'],instance=m['instance'],system_id=m['system_id'],port=m['port'],namespace=m['namespace'],
                ready=self.fresh(m),status=m['status'],position=m['pose'],truth=m['truth'],last_service=m['result'],
                estimated_speed_m_s=m.get('speed'),estimate_stamp_s=m.get('pose_stamp')) for m in self.members.values()]
            recent=[];alt_recent=[]
            if self.formation_errors:
                recent=[e for e in self.formation_errors if now-e[0]<10.]
                alt_recent=[e for e in self.altitude_errors if now-e[0]<10.]
                formation_rms=math.sqrt(sum(e[2]**2 for e in recent)/len(recent)) if recent else None
                altitude_rms=math.sqrt(sum(e[2]**2 for e in alt_recent)/len(alt_recent)) if alt_recent else None
            else:
                formation_rms=None;altitude_rms=None;
            self.pub.publish(String(data=json.dumps(dict(schema_version=1,session_id=self.session['session_id'],
                map=self.session['map'],backend='Gazebo Harmonic / native PX4',directory=self.session['directory'],
                operator_id=self.operator,operator_fresh=operator_fresh,mode=self.mode,reason=self.reason,members=rows,
                active_targets=list(self.targets),anchor=self.anchor,spacing=self.spacing,
                slots=({name:slot.tolist() for name,slot in slots(self.anchor,self.order,self.spacing).items()}
                    if self.mode in ('formation','route') and self.anchor is not None else {}),
                estimator=self.session.get('estimator',{}),
                position_reference='Known landed spawn prior until first accepted Takeoff; committed FCU odometry thereafter; simulator truth is separate',
                scope='Experimental actual shared-world multi-FCU controls; flight/swarm/clearance/loss qualification pending',
                formation_rms_m=round(formation_rms,4) if formation_rms is not None else None,
                altitude_rms_m=round(altitude_rms,4) if altitude_rms is not None else None,
                formation_samples=len(recent) if recent else 0,member_loss=dict(self.member_lost),
                loss_policy=self.loss_policy,lost_columns=self.lost_columns,targets=list(self.targets) if self.mode!='idle' else [],
                route=dict(phase=getattr(self,'route_phase','idle'),plan=getattr(self,'route_plan',None),
                    mission=self.route_mission.state() if getattr(self,'route_mission',None) else None)),allow_nan=False)))

    def _clear_formation(self,members,now):
        """Move the anchor when a remaining member's slot lies in a lost member's column."""
        def clear(targets):
            return all(self.scene.segment(m['pose'],targets[m['id']],.8,now+.3,lambda:False) for m in members)
        columns=[c for name,c in self.lost_columns.items() if name not in self.targets]
        try:anchor=clear_anchor(self.anchor,self.order,self.spacing,columns,clear)
        except TimeoutError:anchor=None
        if anchor is None:
            self.hold('No clear formation beside the lost member; command a new group mode')
        elif anchor!=list(self.anchor):
            self.event('formation_moved',anchor=anchor,previous=list(self.anchor))
            self.anchor=anchor;self.reason+='; formation moved clear of the lost member'

    def _route_tick(self,now,operator_fresh):
        job=getattr(self,'route_job',None)
        if job:
            future,generation,names=job
            if generation==self.generation and self.route_phase=='planning' and (not operator_fresh or any(not self.fresh(self.members[name]) or self.members[name]['status']['phase']!='flying' for name in names)):
                self.hold('Formation planner operator/member lost; explicit Plan required')
            if future.done():
                self.route_job=None
                if generation==self.generation and self.route_phase=='planning':
                    try:
                        self.route_plan=future.result();self.route_phase='planned'
                        self.reason='Formation route source-checked; explicit Execute required'
                        self.event('route_planned',plan=self.route_plan)
                    except Exception as exc:
                        self.route_phase='failed';self.reason='Formation planning refused: '+str(exc)
                        self.event('route_plan_failed',reason=str(exc))
        mission=getattr(self,'route_mission',None)
        if self.mode=='route' and mission and mission.phase=='executing':
            names=mission.plan['targets']
            if not operator_fresh:
                self.hold('Formation route operator lost; explicit Plan/Execute required')
            elif any(not self.fresh(self.members[name]) or self.members[name]['status']['phase']!='flying' for name in names):
                # Let tick's common member-loss guard record identities/ages
                # and cancel the route before any per-vehicle command.
                return
            else:
                mission.tick({name:self.members[name]['pose'] for name in names},
                             {name:self.members[name].get('speed') for name in names},
                             {name:self.members[name].get('pose_stamp') for name in names},now)
                self.anchor=mission.anchor
                if mission.phase!='executing':
                    self.route_phase=mission.phase
                    self.event('route_finished',result=mission.state())
                    self.hold(mission.reason)

    def close(self):
        if self.context.ok():self.hold('Aerial shared session closing')
        if hasattr(self,'route_token'):self.route_token.set()
        if hasattr(self,'route_worker'):self.route_worker.shutdown(wait=True,cancel_futures=True)
        if self.formation_errors:
            all_errors=[e[2] for e in self.formation_errors]
            all_alt=[e[2] for e in self.altitude_errors]
            self.event('session_summary',mode=self.mode,
                formation_rms_m=round(math.sqrt(sum(e*e for e in all_errors)/len(all_errors)),4),
                formation_max_m=round(max(all_errors),4),
                altitude_rms_m=round(math.sqrt(sum(e*e for e in all_alt)/len(all_alt)),4),
                altitude_max_m=round(max(all_alt),4),
                samples=len(all_errors),
                member_loss={m:bool(v) for m,v in self.member_lost.items()})
        self.events.close()
