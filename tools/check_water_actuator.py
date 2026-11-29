"""Check thrust signs, braking, saturation and sensor-loss gating without a vehicle."""
import argparse,ast,json,math
from pathlib import Path
from types import SimpleNamespace as S
from amphibious_control.water_actuator import WaterActuator,compute_thrusters
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import String
p=argparse.ArgumentParser();p.add_argument('output');a=p.parse_args();out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
checks={}
def retain(name,forces,condition):checks[name]={'forces':forces,'passed':bool(condition)}
f=compute_thrusters(.35,0,0,0);retain('forward_acceleration',f,f['left_n']>0 and f['right_n']>0 and abs(f['left_n']-f['right_n'])<1e-12)
f=compute_thrusters(-.35,0,0,0);retain('reverse_acceleration',f,f['left_n']<0 and f['right_n']<0)
f=compute_thrusters(0,.2,0,0);torque=.27*(f['right_n']-f['left_n']);retain('positive_yaw_physical_mount_sign',f,f['left_n']<0<f['right_n'] and torque>0)
f=compute_thrusters(0,-.2,0,0);retain('negative_yaw_physical_mount_sign',f,f['right_n']<0<f['left_n'])
f=compute_thrusters(0,0,.3,0);retain('zero_target_active_longitudinal_brake',f,f['enabled'] and f['left_n']<0 and f['right_n']<0)
f=compute_thrusters(0,0,0,.3);retain('zero_target_active_yaw_brake',f,f['left_n']>0>f['right_n'])
f=compute_thrusters(3,2,-2,-1);retain('force_saturation',f,abs(f['left_n'])<=100 and abs(f['right_n'])<=100 and max(abs(f['left_n']),abs(f['right_n']))==100)
f=compute_thrusters(0,0,.3,.1,enabled=False);retain('disabled_actuation_preserves_passive_coast',f,not f['enabled'] and f['left_n']==f['right_n']==0)
f=compute_thrusters(float('nan'),0,.2,0);retain('invalid_numeric_command',f,not f['enabled'] and f['left_n']==f['right_n']==0)
class Publisher:
 def __init__(self):self.messages=[]
 def publish(self,message):self.messages.append(message)
n=object.__new__(WaterActuator);n.target=None;n.measured=None;n.source='waiting';n.command_stamp=n.measurement_stamp=n.source_stamp=None;n.previous_time=None;clock=[10.];n.now=lambda:clock[0];params={'forward_gain':80.,'turn_gain':75.,'forward_feedforward':10.5,'turn_feedforward':22.5,'maximum_force':100.,'measurement_timeout':.5,'command_timeout':.5,'source_timeout':.5};n.p=lambda key:params[key];n.force_pub=Publisher();n.status_pub=Publisher();target=Twist();n.command(target);n.control_source(String(data='navigation'));odom=Odometry();odom.header.stamp.sec=10;odom.twist.twist.linear.x=.3;n.odometry(odom);n.tick();actual=n.force_pub.messages[-1];checks['actual_message_zero_goal_brake']={'force_message_xyz':[actual.x,actual.y,actual.z],'status':json.loads(n.status_pub.messages[-1].data),'passed':actual.x==-24 and actual.y==-24 and actual.z==1}
n.control_source(String(data='emergency_stop'));n.tick();actual=n.force_pub.messages[-1];checks['actual_emergency_source_disable']={'xyz':[actual.x,actual.y,actual.z],'passed':actual.x==actual.y==actual.z==0}
n.control_source(String(data='navigation'));clock[0]=10.7;n.command(target);n.control_source(String(data='navigation'));n.tick();actual=n.force_pub.messages[-1];checks['actual_stale_odometry_disable']={'xyz':[actual.x,actual.y,actual.z],'status':json.loads(n.status_pub.messages[-1].data),'passed':actual.z==0 and actual.x==actual.y==0}
clock[0]=9.;n.tick();actual=n.force_pub.messages[-1];checks['clock_reset_clears_old_forces']={'xyz':[actual.x,actual.y,actual.z],'passed':actual.x==actual.y==actual.z==0}
source=Path('/work/src/amphibious_control/amphibious_control/water_actuator.py');tree=ast.parse(source.read_text());subscriptions=[node.args[1].value for node in ast.walk(tree) if isinstance(node,ast.Call) and isinstance(node.func,ast.Attribute) and node.func.attr=='create_subscription' and len(node.args)>1 and isinstance(node.args[1],ast.Constant)];checks['actual_source_subscription_audit']={'topics':subscriptions,'passed':set(subscriptions)=={'/cmd_vel','/control/source','/odom'}}
result={'passed':all(value['passed'] for value in checks.values()),'test_type':'Offline force-law, actual ROS message objects, freshness and source-code input checks; no vehicle dynamics were simulated','checks':checks};(out/'water_actuator_check.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2));raise SystemExit(0 if result['passed'] else 1)
