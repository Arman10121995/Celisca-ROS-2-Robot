"""How often does a 20 ms sim-time timer fire per 20 ms clock message, for truncated and rounded stamps?"""
import collections, sys, time, rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rosgraph_msgs.msg import Clock
from builtin_interfaces.msg import Time
def stamp(t, exact):
    if exact: return Time(sec=(n:=round(t*1e9))//10**9, nanosec=n%10**9)
    s=int(t); return Time(sec=s, nanosec=int((t-s)*1e9))
rclpy.init()
for exact in (False, True):
  for start in (1, 7, 14, 22, 29, 33, 50, 71):   # first clock message the node sees
    src=Node('src'); pub=src.create_publisher(Clock,'/clock',10)
    node=Node('pol',parameter_overrides=[Parameter('use_sim_time',value=True)]); fired=[]
    node.create_timer(.02, lambda: fired.append(1))
    time.sleep(.3); hist=collections.Counter(); first=stamp(start*10*.002,exact)
    for k in range(start,start+300):
        fired.clear(); pub.publish(Clock(clock=stamp(k*10*.002,exact)))
        end=time.monotonic()+.004
        while time.monotonic()<end: rclpy.spin_once(node,timeout_sec=.001)
        if k>start+2: hist[len(fired)]+=1
    print('rounded' if exact else 'truncated','first stamp %d.%09d'%(first.sec,first.nanosec),'ticks per clock message:',dict(sorted(hist.items())),flush=True)
    node.destroy_node(); src.destroy_node()
rclpy.shutdown()
