"""Record Gazebo contact reports; optionally terminate the collision control run."""
import argparse,json,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from ros_gz_interfaces.msg import Contacts
from std_srvs.srv import SetBool
p=argparse.ArgumentParser();p.add_argument('output');p.add_argument('--stop-on-contact',action='store_true');p.add_argument('--seconds',type=float,default=80);args=p.parse_args();out=Path(args.output);out.mkdir(parents=True,exist_ok=True)
rclpy.init();n=Node('contact_monitor',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)]);events=[];count=0
f=(out/'contacts.jsonl').open('w')
def cb(m):
 global count
 count+=1
 for c in m.contacts:
  e={'t':m.header.stamp.sec+m.header.stamp.nanosec*1e-9,'collision1':c.collision1.name,'collision2':c.collision2.name,'depths_m':list(c.depths)}
  if 'amphibious' in e['collision1']+e['collision2']:events.append(e);f.write(json.dumps(e)+'\n');f.flush()
n.create_subscription(Contacts,'/cone/contacts',cb,10);client=n.create_client(SetBool,'/control/emergency_stop');start=time.monotonic()
while time.monotonic()-start<args.seconds:
 rclpy.spin_once(n,timeout_sec=.05)
 if events and args.stop_on_contact:
  client.wait_for_service(timeout_sec=3);future=client.call_async(SetBool.Request(data=True));rclpy.spin_until_future_complete(n,future,timeout_sec=3);break
summary={'contact_messages':count,'vehicle_contact_events':len(events),'first_contact':events[0] if events else None,'wall_seconds':time.monotonic()-start,'stop_on_contact':args.stop_on_contact};(out/'contact_summary.json').write_text(json.dumps(summary,indent=2));print(summary);f.close();n.destroy_node();rclpy.shutdown()
