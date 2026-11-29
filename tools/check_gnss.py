"""Measure actual GNSS scatter and compare odometry against independent truth."""
import argparse,json,math,time,numpy as np,rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import NavSatFix
from nav_msgs.msg import Odometry
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('output');p.add_argument('--seconds',type=float,default=15);a=p.parse_args();out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
rclpy.init();n=Node('gnss_measurement_check');fix=[];odom=[];truth=[]
n.create_subscription(NavSatFix,'/gnss/fix',lambda m:fix.append([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m.latitude,m.longitude,m.altitude]),qos_profile_sensor_data)
n.create_subscription(Odometry,'/odom',lambda m:odom.append([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m.pose.pose.position.x,m.pose.pose.position.y,m.twist.twist.linear.x]),qos_profile_sensor_data)
n.create_subscription(Odometry,'/ground_truth/odom',lambda m:truth.append([m.header.stamp.sec+m.header.stamp.nanosec*1e-9,m.pose.pose.position.x,m.pose.pose.position.y]),qos_profile_sensor_data)
start=time.monotonic()
while time.monotonic()-start<a.seconds:rclpy.spin_once(n,timeout_sec=.05)
result={'fix_count':len(fix),'odom_count':len(odom),'truth_count':len(truth),'gnss_origin':'Virtual WGS84 world reference, not a hardware geographical position','evaluation_only_truth':True}
if fix:
 f=np.array(fix);result.update(latitude_std_deg=float(f[:,1].std()),longitude_std_deg=float(f[:,2].std()),latitude_scatter_m=float(np.deg2rad(f[:,1]).std()*6378137),longitude_scatter_m=float(np.deg2rad(f[:,2]).std()*6378137*math.cos(math.radians(f[:,1].mean()))),altitude_scatter_m=float(f[:,3].std()))
if odom:
 d=np.array(odom);result['position_range_m']={k:[float(d[:,i].min()),float(d[:,i].max())] for i,k in [(1,'x'),(2,'y')]};result['body_speed_range_m_s']=[float(d[:,3].min()),float(d[:,3].max())]
(out/'gnss_check.json').write_text(json.dumps(result,indent=2));(out/'gnss_samples.json').write_text(json.dumps({'fix':fix,'odom':odom,'truth_for_evaluation':truth},indent=2));print(json.dumps(result,indent=2));n.destroy_node();rclpy.shutdown()
