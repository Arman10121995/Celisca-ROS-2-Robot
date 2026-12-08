#!/usr/bin/env python3
"""Rolling-contact snake odometry from encoders, source FK and native IMU.

Independent body truth is deliberately absent. Contact inconsistency, large
tilt, stale inputs and resets suspend output rather than inventing movement.
"""
import json
import math
from pathlib import Path
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu,JointState
from std_msgs.msg import String
from tf2_ros import TransformBroadcaster
from robot_lab_utils.serpentine_model import SerpentineModel,encoder_velocity

# A wheel counts as rolling support if it touched within this much simulated time. On PyBullet's rigid
# contacts about 4 of the 20 wheels carry the snake (about 10 N each) and the rest read 0 N while on or
# within millimetres of the floor; MuJoCo spreads the load over all 20. With instantaneous contacts the
# PyBullet fit used 4 wheels, failed about one sample in five and stopped navigation (2026-12-08).
SUPPORT_HOLD_S=.3
# Each support wheel is weighted by its contact load plus this floor (N): a held wheel that carries nothing
# keeps the fit's rank but barely moves it. With equal weights the barely touching PyBullet wheels, which
# hardly turn, made the odometry measure 48 % of the distance driven straight (2026-12-08).
LOAD_WEIGHT_FLOOR_N=.05


def _stamp(msg):
    return msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9


class SerpentineOdometry(Node):
    def __init__(self):
        super().__init__('serpentine_encoder_odometry')
        for key,value in dict(description_file='',gait_config='',initial_drive_yaw=0.).items():self.declare_parameter(key,value)
        self.model=SerpentineModel(Path(self.get_parameter('description_file').value).read_text(),self.get_parameter('gait_config').value)
        self.reference=float(self.get_parameter('initial_drive_yaw').value)
        self.imu=self.contacts=self.previous=None;self.imu_at=self.contacts_at=-math.inf
        self.position=np.zeros(2);self.last_stamp=self.engine_stamp=None;self.invalidated=False;self.samples=0;self.state_at=-math.inf
        self.covariance=.0001
        self.missing_travel_bound=0.
        self.touched={};self.loads={}
        self.pending=None
        self.pub=self.create_publisher(Odometry,'/gait/odometry',10)
        self.state=self.create_publisher(String,'/gait/odometry_state',10);self.tf=TransformBroadcaster(self)
        self.create_subscription(Imu,'/imu/out',self.observe_imu,qos_profile_sensor_data)
        self.create_subscription(String,'/gait/contacts',self.observe_contacts,10)
        self.create_subscription(JointState,'/joint_states',self.observe_joints,10)

    def observe_imu(self,msg):
        q=msg.orientation;v=[q.x,q.y,q.z,q.w,msg.angular_velocity.z]
        if np.isfinite(v).all() and abs(sum(x*x for x in v[:4])-1)<.02:
            self.imu=msg;self.imu_at=time.monotonic()
            if self.pending is not None and _stamp(msg)>=_stamp(self.pending)-1e-6:
                pending,self.pending=self.pending,None
                self.process(pending)

    def observe_contacts(self,msg):
        try:
            data=json.loads(msg.data);stamp=float(data['sim_time'])
            if self.engine_stamp is not None and stamp<self.engine_stamp:self.invalidated=True
            self.engine_stamp=stamp
            if all(math.isfinite(v) and v>=0 for v in data['normal_forces_N'].values()):
                self.contacts=data;self.contacts_at=time.monotonic()
                self.touched.update({name:stamp for name,force in data['normal_forces_N'].items() if force>.02})
                self.loads=dict(data['normal_forces_N'])
        except (ValueError,TypeError,KeyError):return

    def observe_joints(self,msg):
        # Use the IMU sample of this joint sample's own instant. The PyBullet spawner publishes joint states
        # just before the IMU of the same tick, so the latest IMU was one tick old; with the head's yaw rate
        # swinging fast on rigid contacts that alone failed the rolling fit (about 70 samples per run, 4 with
        # matched rates, 2026-12-08). Hold the sample until that IMU arrives; a held sample whose IMU never
        # comes is processed as before when the next joint sample arrives.
        if self.imu is not None and _stamp(self.imu)<_stamp(msg)-1e-6:
            pending,self.pending=self.pending,msg
            if pending is not None:self.process(pending)
            return
        self.pending=None
        self.process(msg)

    def process(self,msg):
        if self.invalidated or self.imu is None or self.contacts is None:return
        now=time.monotonic();stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        if max(now-self.imu_at,now-self.contacts_at)>.5:return
        imu_stamp=self.imu.header.stamp.sec+self.imu.header.stamp.nanosec*1e-9
        if abs(imu_stamp-stamp)>.15 or abs(self.contacts['clock_time']-stamp)>.15:return
        if self.last_stamp is not None and stamp<=self.last_stamp:
            if stamp<self.last_stamp:self.invalidated=True
            return
        if len(msg.name)!=len(msg.position) or len(msg.name)!=len(msg.velocity):return
        positions=dict(zip(msg.name,msg.position));rates=dict(zip(msg.name,msg.velocity))
        required=self.model.names+['wheel_'+str(i)+'_'+side+'_joint' for i in range(self.model.count) for side in ('left','right')]
        if any(name not in positions or name not in rates or not math.isfinite(positions[name]) or not math.isfinite(rates[name]) for name in required):return
        q=self.imu.orientation
        tilt=math.acos(max(-1.,min(1.,1-2*(q.x*q.x+q.y*q.y))))
        if tilt>.3 or self.contacts['normal_forces_N'].get('body',0.)>1.:return
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))-self.reference
        yaw=math.atan2(math.sin(yaw),math.cos(yaw));angular=self.imu.angular_velocity.z
        current,relative_velocities=self.model.wheel_kinematics(positions,rates)
        relative_heading=self.model.drive_heading(positions)
        drive_yaw=yaw+relative_heading
        supports={name for name in current if stamp-self.touched.get(name,-math.inf)<=SUPPORT_HOLD_S}
        previous,self.previous=self.previous,(current,supports,drive_yaw)
        old,self.last_stamp=self.last_stamp,stamp
        if previous is None:return
        dt=stamp-old
        try:
            velocity,scatter=encoder_velocity(previous[0],current,{name:rates[name+'_joint'] for name in current},
                supports,dt,angular,float(self.model.config['wheel_radius']),relative_velocities=relative_velocities,
                max_outliers=2,weights={name:LOAD_WEIGHT_FLOOR_N+self.loads.get(name,0.) for name in supports})
        except ValueError as exc:
            if 0<dt<=.5:
                # Unobserved travel at twice the configured top speed: the
                # calibrated wave reaches 0.074-0.085 m/s at max_speed 0.08
                # (2026-11-20). The 0.5 m/s constant predates that calibration
                # and exhausted the 0.1 m bound after a few invalid samples.
                bound=2*float(self.model.config['max_speed'])
                self.covariance+=(bound*dt)**2;self.missing_travel_bound+=bound*dt
            self.state.publish(String(data=json.dumps(dict(valid=False,measurement_valid=False,reason=str(exc),samples=self.samples,
                pose_uncertainty_exceeded=self.covariance>.04 or self.missing_travel_bound>.1,
                missing_travel_bound_m=self.missing_travel_bound,position_std_m=math.sqrt(self.covariance)))))
            return
        c,s=math.cos(yaw),math.sin(yaw)
        self.position+=np.array([[c,-s],[s,c]])@velocity*dt
        self.covariance+=(.00002+scatter*scatter*.01)*dt
        output=Odometry();output.header.stamp=msg.header.stamp;output.header.frame_id='gait/odom';output.child_frame_id='gait/base_footprint'
        output.pose.pose.position.x,output.pose.pose.position.y=map(float,self.position)
        output.pose.pose.orientation.z=math.sin(drive_yaw/2);output.pose.pose.orientation.w=math.cos(drive_yaw/2)
        c,s=math.cos(relative_heading),math.sin(relative_heading)
        output.twist.twist.linear.x,output.twist.twist.linear.y=map(float,np.array([[c,s],[-s,c]])@velocity)
        output.twist.twist.angular.z=math.atan2(math.sin(drive_yaw-previous[2]),math.cos(drive_yaw-previous[2]))/dt
        output.pose.covariance[0]=output.pose.covariance[7]=self.covariance;output.pose.covariance[35]=.001
        self.pub.publish(output)
        transform=TransformStamped();transform.header=output.header;transform.child_frame_id='gait/base_footprint'
        transform.transform.translation.x,transform.transform.translation.y=map(float,self.position)
        transform.transform.rotation=output.pose.pose.orientation
        trunk=TransformStamped();trunk.header.stamp=msg.header.stamp;trunk.header.frame_id='gait/base_footprint';trunk.child_frame_id='gait/base_link'
        trunk.transform.translation.z=float(self.model.config['standing_height'])
        trunk.transform.rotation.z=math.sin(-relative_heading/2);trunk.transform.rotation.w=math.cos(-relative_heading/2)
        self.tf.sendTransform([transform,trunk]);self.samples+=1
        # Every tenth sample, and at least every 0.2 wall s: the controller
        # needs a valid state within 0.6 s, and ten samples took ~0.55 s on
        # PyBullet at 0.36x real time (2026-11-20, navigation interrupted).
        if self.samples%10==0 or time.monotonic()-self.state_at>=.2:
            self.state_at=time.monotonic()
            self.state.publish(String(data=json.dumps(dict(valid=self.covariance<=.04 and self.missing_travel_bound<=.1,measurement_valid=True,samples=self.samples,supports=sorted(supports),
            pose_uncertainty_exceeded=self.covariance>.04 or self.missing_travel_bound>.1,missing_travel_bound_m=self.missing_travel_bound,
            position_std_m=math.sqrt(self.covariance),
            position=self.position.tolist(),velocity_scatter_m_s=scatter,
            source='Actual unpowered wheel encoders + source spine FK + measured rolling contacts + native IMU; no body truth'),allow_nan=False)))


def main(args=None):
    from robot_lab_utils.process_lifetime import exit_with_parent
    exit_with_parent();rclpy.init(args=args);node=SerpentineOdometry()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
