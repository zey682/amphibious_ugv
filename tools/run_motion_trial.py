"""Run a bounded command sequence and retain actual simulator measurements."""
import argparse,csv,json,time,math
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64
p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--water',action='store_true');p.add_argument('--shore',action='store_true');args=p.parse_args()
out=Path(args.output);out.mkdir(parents=True,exist_ok=True)
sequence=[('settle',3,0,0),('forward',5,.5,0),('stop',2,0,0),('reverse',3,-.3,0),('stop2',2,0,0),('left_turn',3,0,.4),('stop3',2,0,0),('curve',3,.35,.25),('final_stop',3,0,0)]
if args.water:sequence=[('float_settle',15,0,0),('water_forward',5,.4,0),('water_stop',6,0,0),('water_turn',4,0,.3),('water_final_stop',8,0,0)]
if args.shore:sequence=[('shore_settle',4,0,0),('enter_water',18,.4,0),('float_coast',6,0,0),('reverse_to_shore',26,-.4,0),('shore_stop',4,0,0)]
rclpy.init();node=Node('motion_trial',parameter_overrides=[Parameter('use_sim_time',value=True)])
pub=node.create_publisher(Twist,'/cmd_vel/manual',10);rows=[];state={'phase':'waiting','v':0.,'w':0.,'fraction':0.,'buoyancy':0.};start=None;phase_index=0;phase_start=0;previous=-1;deadline=time.monotonic()+160

def record(msg):
 q=msg.pose.pose.orientation;yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));pos=msg.pose.pose.position;vel=msg.twist.twist
 rows.append([msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9,state['phase'],pos.x,pos.y,pos.z,yaw,vel.linear.x,vel.linear.y,vel.linear.z,vel.angular.z,state['v'],state['w'],state['fraction'],state['buoyancy']])
node.create_subscription(Odometry,'/ground_truth/odom',record,qos_profile_sensor_data)
node.create_subscription(Float64,'/water/submerged_fraction',lambda m:state.update(fraction=m.data),10)
node.create_subscription(Float64,'/water/buoyancy_n',lambda m:state.update(buoyancy=m.data),10)
try:
 while rclpy.ok() and time.monotonic()<deadline:
  rclpy.spin_once(node,timeout_sec=.02);now=node.get_clock().now().nanoseconds*1e-9
  if not rows or now<=0:continue
  if start is None:start=now;phase_start=now
  if now-phase_start>=sequence[phase_index][1]:
   phase_index+=1;phase_start=now
   if phase_index==len(sequence):break
  name,duration,v,w=sequence[phase_index]
  if phase_index!=previous:
   print(name,now,flush=True);(out/'当前阶段.txt').write_text(name);previous=phase_index
  state.update(phase=name,v=v,w=w);cmd=Twist();cmd.linear.x=float(v);cmd.angular.z=float(w);pub.publish(cmd)
finally:
 pub.publish(Twist())
 with (out/'telemetry.csv').open('w') as f:
  wr=csv.writer(f);wr.writerow(['t','phase','x','y','z','yaw','u','v','heave','r','cmd_v','cmd_w','submerged_fraction','buoyancy_n']);wr.writerows(rows)
 summary={}
 for name,_,_,_ in sequence:
  data=[r for r in rows if r[1]==name]
  if data:summary[name]={'samples':len(data),'first':data[0],'last':data[-1]}
 (out/'summary.json').write_text(json.dumps({'complete':phase_index==len(sequence),'phases':summary},indent=2));node.destroy_node();rclpy.shutdown()
