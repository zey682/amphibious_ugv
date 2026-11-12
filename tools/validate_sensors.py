"""Measure received ROS sensor messages and save the first frame unchanged."""
import json,time,argparse
from pathlib import Path
import numpy as np
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo,PointCloud2,Imu
from tf2_ros import Buffer,TransformListener
p=argparse.ArgumentParser();p.add_argument('output');p.add_argument('--seconds',type=float,default=30);args=p.parse_args()
out=Path(args.output);out.mkdir(parents=True,exist_ok=True)
rclpy.init();node=Node('sensor_validation',parameter_overrides=[rclpy.parameter.Parameter('use_sim_time',value=True)])
buffer=Buffer();listener=TransformListener(buffer,node);records={};subscriptions=[]
def callback(topic,msg):
 stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
 if topic not in records:
  rec={'count':0,'first_stamp':stamp,'frame':msg.header.frame_id};records[topic]=rec
  if isinstance(msg,Image):
   rec.update(width=msg.width,height=msg.height,encoding=msg.encoding)
   stem=topic.strip('/').replace('/','_')
   if msg.encoding=='rgb8':cv2.imwrite(str(out/(stem+'.png')),cv2.cvtColor(np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.width,3),cv2.COLOR_RGB2BGR))
   elif msg.encoding=='32FC1':
    data=np.frombuffer(msg.data,np.float32).reshape(msg.height,msg.width);np.save(out/(stem+'.npy'),data)
    finite=data[np.isfinite(data)];rec.update(finite_fraction=float(len(finite)/data.size),depth_min_m=float(finite.min()) if len(finite) else None,depth_max_m=float(finite.max()) if len(finite) else None)
  elif isinstance(msg,PointCloud2):
   rec.update(width=msg.width,height=msg.height,point_step=msg.point_step,row_step=msg.row_step,fields=[{'name':f.name,'offset':f.offset,'datatype':f.datatype} for f in msg.fields]);(out/'lidar_first_frame.bin').write_bytes(bytes(msg.data))
  elif isinstance(msg,CameraInfo):rec.update(width=msg.width,height=msg.height,k=list(msg.k))
 rec=records[topic];rec['count']+=1;rec['last_stamp']=stamp
names=[f'rgb_{i}' for i in range(8)]+['depth_front','depth_rear']
topics=[('/'+n+'/image',Image) for n in names]+[('/'+n+'/camera_info',CameraInfo) for n in names]+[('/depth_front/depth',Image),('/depth_rear/depth',Image),('/lidar/points',PointCloud2),('/imu/data',Imu)]
for topic,typ in topics:subscriptions.append(node.create_subscription(typ,topic,lambda m,t=topic:callback(t,m),qos_profile_sensor_data))
start=time.monotonic();simstart=None
while time.monotonic()-start<args.seconds:
 rclpy.spin_once(node,timeout_sec=.05)
 if simstart is None and node.get_clock().now().nanoseconds:simstart=node.get_clock().now().nanoseconds*1e-9
end=node.get_clock().now().nanoseconds*1e-9
for rec in records.values():
 dt=rec['last_stamp']-rec['first_stamp'];rec['sim_hz']=(rec['count']-1)/dt if dt>0 else 0
 rec['tf_to_base']=buffer.can_transform('base_link',rec['frame'],rclpy.time.Time())
result={'wall_seconds':time.monotonic()-start,'sim_seconds':end-(simstart or end),'topics':records,'missing':[t for t,_ in topics if t not in records]}
result['passed']=not result['missing'] and all(r['tf_to_base'] for r in records.values()) and records.get('/lidar/points',{}).get('height')==128
(out/'sensor_validation.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2));node.destroy_node();rclpy.shutdown()
