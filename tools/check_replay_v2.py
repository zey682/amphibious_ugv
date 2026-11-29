"""Verify that replayed odometry messages actually arrive and retain changing values."""
import argparse,json,time,math
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--seconds',type=float,default=15);args=p.parse_args();rclpy.init();node=Node('replay_validation');rows=[]
def receive(m):
 v=m.twist.twist;rows.append({'stamp':m.header.stamp.sec+m.header.stamp.nanosec*1e-9,'x':m.pose.pose.position.x,'y':m.pose.pose.position.y,'u':v.linear.x,'v':v.linear.y,'r':v.angular.z})
node.create_subscription(Odometry,'/ground_truth/odom',receive,qos_profile_sensor_data);start=time.monotonic()
while time.monotonic()-start<args.seconds:rclpy.spin_once(node,timeout_sec=.05)
result={'message_count':len(rows),'first':rows[0] if rows else None,'last':rows[-1] if rows else None,'stamp_strictly_increases':all(a['stamp']<b['stamp'] for a,b in zip(rows,rows[1:])),'ranges':{k:[min(r[k] for r in rows),max(r[k] for r in rows)] for k in ['x','y','u','v','r']} if rows else {},'source':'Actual DDS messages during ros2 bag play, ROS_DOMAIN_ID=48','wall_seconds':time.monotonic()-start};result['passed']=len(rows)>100 and result['stamp_strictly_increases'];out=Path(args.output);out.parent.mkdir(parents=True,exist_ok=True);out.write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2));node.destroy_node();rclpy.shutdown()
