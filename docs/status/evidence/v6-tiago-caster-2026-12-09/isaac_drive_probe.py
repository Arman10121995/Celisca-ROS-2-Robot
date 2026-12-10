"""The 2026-11-14 TIAGo Isaac drive check (tiago-source-20261114/isaac_probe.py), output to $PROBE_OUT."""
import json, math, shlex, subprocess, time
from pathlib import Path
import rclpy
from std_msgs.msg import String, Empty
from sensor_msgs.msg import Image, JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_srvs.srv import Trigger
from robot_lab_gui.process_control import stop_owned_launch
import os
source=Path('/workspace/molar/robot_lab_runtime/tiago-source-20261114')
out=Path(os.environ['PROBE_OUT']);out.mkdir(parents=True,exist_ok=True)
command=shlex.split(json.loads((source/'gui-result.json').read_text())['command'])
command=[a.replace('simulator:=mujoco','simulator:=isaac') for a in command]
command=[a for a in command if not a.startswith(('gui:=','start_rviz:='))]+['gui:=false','start_rviz:=false']
log=(out/'isaac-launch.log').open('w');process=subprocess.Popen(command,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
rclpy.init();node=rclpy.create_node('tiago_source_control_probe')
states=[];odoms=[];images=[];joints=[]
node.create_subscription(String,'/molar/articulation/state',lambda m: states.append(dict(wall=time.monotonic(),state=json.loads(m.data))),10)
node.create_subscription(Odometry,'/odom/ground_truth',lambda m:odoms.append(dict(wall=time.monotonic(),t=m.header.stamp.sec+m.header.stamp.nanosec*1e-9,x=m.pose.pose.position.x,y=m.pose.pose.position.y,z=m.pose.pose.position.z,v=m.twist.twist.linear.x,w=m.twist.twist.angular.z)),10)
node.create_subscription(Image,'/oakd/rgb/image_raw',lambda m:images.append(dict(stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9,frame=m.header.frame_id,width=m.width,height=m.height)),5)
node.create_subscription(JointState,'/joint_states',lambda m:joints.append(dict(names=list(m.name),positions=list(m.position))),10)
heart=node.create_publisher(Empty,'/molar/articulation/heartbeat',1)
commands=node.create_publisher(String,'/molar/articulation/command',1)
drive=node.create_publisher(Twist,'/key_vel',10);stop=node.create_client(Trigger,'/molar/articulation/stop')
report=dict(command=command,scope='Normal GUI-derived launch with viewers disabled; source motors only. Head/finger targets, base forward and Stop. No pose writes or object mission.')
start=time.monotonic();last=0.;phase='settle';phase_at=start;before={};success=False;state_started=None
try:
 while time.monotonic()-start<100.:
  rclpy.spin_once(node,timeout_sec=.02);now=time.monotonic()
  if process.poll() is not None:raise RuntimeError('Launch exited '+str(process.poll()))
  if now-last>.1:
   heart.publish(Empty());last=now
   twist=Twist()
   if phase=='drive':twist.linear.x=.12
   drive.publish(twist)
  if not states:continue
  state=states[-1]['state']
  if state_started is None:state_started=now
  if state.get('fault'):raise RuntimeError(state['fault'])
  channels={c['name']:c for c in state['channels']}
  if phase=='settle' and now-state_started>3. and state['initialized'] and not state['base_inhibited'] and odoms and abs(odoms[-1]['v'])<.01 and abs(odoms[-1]['w'])<.02:
   before={n:channels[n]['measured'] for n in ('head_1_joint','gripper_left_finger_joint','gripper_right_finger_joint')}
   request=dict(plant_id=state['plant_id'],targets=dict(head_1_joint=.20,gripper_left_finger_joint=.015,gripper_right_finger_joint=.025,torso_lift_joint=.02,arm_4_joint=.10))
   commands.publish(String(data=json.dumps(request)));report['request']=request;phase='joints';phase_at=now
  elif phase=='joints' and now-phase_at>6.:
   targets=report['request']['targets'];errors={n:abs(channels[n]['measured']-t) for n,t in targets.items()}
   report['joint_errors']=errors;report['joint_before']=before;report['joint_after']={n:channels[n]['measured'] for n in targets}
   assert errors['head_1_joint']<.02 and max(errors[n] for n in targets if 'finger' in n)<.005,errors
   assert errors['torso_lift_joint']<.005 and errors['arm_4_joint']<.02,errors
   if not state['base_inhibited']:
    assert stop.wait_for_service(timeout_sec=.5)
    handoff=stop.call_async(Trigger.Request());phase='handoff';phase_at=now
  elif phase=='handoff' and now-phase_at>1. and handoff.done() and not state['base_inhibited']:
   assert handoff.result().success
   report['arm_to_drive_stop_ack']=True;report['drive_start']=odoms[-1];phase='drive';phase_at=now
  elif phase=='drive' and odoms[-1]['t']-report['drive_start']['t']>4.:
   report['drive_end']=odoms[-1];drive.publish(Twist());phase='stop';phase_at=now
   if stop.wait_for_service(timeout_sec=.5):report['stop_requested']=True;stop.call_async(Trigger.Request())
  elif phase=='stop' and odoms[-1]['t']-report['drive_end']['t']>2.:
   report['stopped']=odoms[-1]
   report['distance_m']=math.hypot(report['drive_end']['x']-report['drive_start']['x'],report['drive_end']['y']-report['drive_start']['y'])
   assert report['distance_m']>.10,report
   assert abs(odoms[-1]['v'])<.025,odoms[-1]
   assert images,'No actual source-camera frames'
   success=True;break
 report.update(success=success,phase=phase,wall_s=time.monotonic()-start,states=len(states),odom_messages=len(odoms),image_messages=len(images),latest_image=images[-1] if images else None,latest_state=states[-1] if states else None)
 assert success,report
except Exception as exc:
 report['error']=repr(exc);raise
finally:
 try:drive.publish(Twist())
 except Exception:pass
 try:node.destroy_node();rclpy.shutdown()
 except Exception:pass
 stop_owned_launch(process);process.wait(timeout=20);log.close()
 report['launch_returncode']=process.returncode
 (out/'isaac-result.json').write_text(json.dumps(report,indent=2)+'\n')
 (out/'isaac-trace.json').write_text(json.dumps(dict(states=states,odom=odoms,joints=joints,images=images),indent=2)+'\n')
 print(json.dumps(report,indent=2))
