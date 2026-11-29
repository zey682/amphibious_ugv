"""Record observed simulator and command data for keyboard and terrain trials."""
import argparse,csv,json,math,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String,Float64
p=argparse.ArgumentParser();p.add_argument('output');p.add_argument('--seconds',type=float,default=80);a=p.parse_args();out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
rclpy.init();node=Node('telemetry_recorder',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)]);f=(out/'telemetry.csv').open('w');w=csv.writer(f);w.writerow(['t','phase','x','y','z','yaw','u','v','heave','r','cmd_v','cmd_w','submerged_fraction','buoyancy_n','roll','pitch']);state={'phase':'keyboard','v':0.,'w':0.,'fraction':0.,'buoyancy':0.};count=0
node.create_subscription(Twist,'/cmd_vel',lambda m:state.update(v=m.linear.x,w=m.angular.z),10)
node.create_subscription(String,'/control/source',lambda m:state.update(phase=m.data),10)
node.create_subscription(Float64,'/water/submerged_fraction',lambda m:state.update(fraction=m.data),10)
node.create_subscription(Float64,'/water/buoyancy_n',lambda m:state.update(buoyancy=m.data),10)
def record(m):
 global count
 p=m.pose.pose.position;q=m.pose.pose.orientation;v=m.twist.twist;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));roll=math.atan2(2*(q.w*q.x+q.y*q.z),1-2*(q.x*q.x+q.y*q.y));pitch=math.asin(max(-1.,min(1.,2*(q.w*q.y-q.z*q.x))))
 w.writerow([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,state['phase'],p.x,p.y,p.z,yaw,v.linear.x,v.linear.y,v.linear.z,v.angular.z,state['v'],state['w'],state['fraction'],state['buoyancy'],roll,pitch]);count+=1
 if count%50==0:f.flush()
node.create_subscription(Odometry,'/ground_truth/odom',record,qos_profile_sensor_data);start=time.monotonic()
try:
 while time.monotonic()-start<a.seconds:rclpy.spin_once(node,timeout_sec=.05)
finally:
 f.close();(out/'recording.json').write_text(json.dumps({'samples':count,'wall_seconds':time.monotonic()-start,'source':'/ground_truth/odom','command':'/cmd_vel','phase':'/control/source'},indent=2));node.destroy_node();rclpy.shutdown()
