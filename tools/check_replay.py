import time,json,argparse
from pathlib import Path
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
p=argparse.ArgumentParser();p.add_argument('--output',default='/evidence/06_记录与建图/数据/replay_validation.json');p.add_argument('--seconds',type=float,default=15);args=p.parse_args()
rclpy.init();n=Node('replay_check');rows=[]
n.create_subscription(Odometry,'/ground_truth/odom',lambda m:rows.append([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m.pose.pose.position.x,m.pose.pose.position.y]),10)
start=time.monotonic()
while time.monotonic()-start<args.seconds:rclpy.spin_once(n,timeout_sec=.05)
result={'domain':48,'messages_received':len(rows),'first':rows[0] if rows else None,'last':rows[-1] if rows else None,'passed':len(rows)>100 and rows[-1][0]>rows[0][0]};Path(args.output).write_text(json.dumps(result,indent=2));print(result);n.destroy_node();rclpy.shutdown()
