"""Exercise command arbitration and latched stop against the running simulation."""
import time,json,argparse
from pathlib import Path
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import SetBool
p=argparse.ArgumentParser();p.add_argument('--output',default='/evidence/03_陆上运动/数据/control_validation.json');args=p.parse_args()
rclpy.init();n=Node('control_validation',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
pubs={k:n.create_publisher(Twist,'/cmd_vel/'+k,10) for k in ['manual','navigation','line']};last={'v':None,'source':None};records=[]
n.create_subscription(Twist,'/cmd_vel',lambda m:last.update(v=m.linear.x,w=m.angular.z),10)
n.create_subscription(String,'/control/source',lambda m:last.update(source=m.data),10)
client=n.create_client(SetBool,'/control/emergency_stop');assert client.wait_for_service(timeout_sec=5)
def run(label,seconds,inputs,source,speed):
 start=n.get_clock().now().nanoseconds*1e-9;deadline=time.monotonic()+15
 while n.get_clock().now().nanoseconds*1e-9-start<seconds and time.monotonic()<deadline:
  for key,v in inputs.items():
   msg=Twist();msg.linear.x=float(v);pubs[key].publish(msg)
  rclpy.spin_once(n,timeout_sec=.03)
 actual=dict(last);passed=actual['source']==source and abs(actual['v']-speed)<1e-8
 records.append({'test':label,'expected_source':source,'expected_v':speed,'actual':actual,'passed':passed})
def stop(flag):
 f=client.call_async(SetBool.Request(data=flag));rclpy.spin_until_future_complete(n,f,timeout_sec=5);assert f.result().success
deadline=time.monotonic()+10
while (n.get_clock().now().nanoseconds==0 or last['v'] is None) and time.monotonic()<deadline:rclpy.spin_once(n,timeout_sec=.05)
assert n.get_clock().now().nanoseconds>0 and last['v'] is not None
run('line_control',1,{'line':.1},'line',.1)
run('navigation_priority',1,{'line':.1,'navigation':.2},'navigation',.2)
run('manual_priority',1,{'line':.1,'navigation':.2,'manual':.3},'manual',.3)
run('timeout',1,{},'timeout',0)
stop(True);run('latched_stop_rejects_motion',1,{'manual':.4},'emergency_stop',0)
stop(False);run('release_without_new_command',1,{},'timeout',0)
run('speed_limit',.8,{'manual':1.5},'manual',.8)
run('final_timeout',1,{},'timeout',0)
out=Path(args.output);out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps({'passed':all(r['passed'] for r in records),'tests':records},indent=2));print(out.read_text());n.destroy_node();rclpy.shutdown()
