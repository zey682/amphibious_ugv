"""Orange segmentation plus registered depth; publish measured surface points."""
import json
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo,PointCloud2
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool

class ConeDetector(Node):
    def __init__(self):
        super().__init__('cone_detector');self.declare_parameter('enabled',True);self.declare_parameter('output','/evidence/08_视觉闭环/数据/视觉开启01')
        self.out=Path(self.get_parameter('output').value);self.out.mkdir(parents=True,exist_ok=True);self.log=(self.out/'detections.jsonl').open('w');self.k=None;self.depth=None;self.depth_stamp=0;self.saved=-10
        self.pub=self.create_publisher(PointCloud2,'/vision/cone_points',10);self.center=self.create_publisher(PointStamped,'/vision/cone_center',10);self.seen=self.create_publisher(Bool,'/vision/cone_seen',10)
        self.create_subscription(CameraInfo,'/depth_front/camera_info',lambda m:setattr(self,'k',m.k),qos_profile_sensor_data)
        self.create_subscription(Image,'/depth_front/depth',self.depth_cb,qos_profile_sensor_data);self.create_subscription(Image,'/depth_front/image',self.image,qos_profile_sensor_data)
    def depth_cb(self,m):self.depth=np.frombuffer(m.data,np.float32).reshape(m.height,m.width);self.depth_stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    def image(self,m):
        stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        if self.k is None or self.depth is None or abs(stamp-self.depth_stamp)>.25:return
        rgb=np.frombuffer(m.data,np.uint8).reshape(m.height,m.width,3);hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV);mask=cv2.inRange(hsv,np.array([0,130,100]),np.array([17,255,255]))
        n,labels,stats,centroids=cv2.connectedComponentsWithStats(mask);best=0
        for i in range(1,n):
            x,y,w,h,area=stats[i]
            if area>30 and h>w*.7 and (best==0 or area>stats[best,4]):best=i
        if best==0:self.seen.publish(Bool(data=False));return
        rows,cols=np.nonzero(labels==best);z=self.depth[rows,cols];valid=np.isfinite(z)&(z>.15)&(z<8)
        rows=rows[valid];cols=cols[valid];z=z[valid]
        if len(z)<10:return
        points=np.column_stack(((cols-self.k[2])*z/self.k[0],(rows-self.k[5])*z/self.k[4],z)).astype(np.float32)[::3]
        center=np.median(points,axis=0);enabled=self.get_parameter('enabled').value
        if enabled:
            self.pub.publish(point_cloud2.create_cloud_xyz32(m.header,points));p=PointStamped();p.header=m.header;p.point.x=float(center[0]);p.point.y=float(center[1]);p.point.z=float(center[2]);self.center.publish(p)
        self.seen.publish(Bool(data=enabled));self.log.write(json.dumps({'t':stamp,'enabled':enabled,'points':len(points),'optical_center_m':center.tolist(),'frame':m.header.frame_id})+'\n');self.log.flush()
        if stamp-self.saved>2:
            bgr=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR);x,y,w,h,area=stats[best];cv2.rectangle(bgr,(x,y),(x+w,y+h),(0,255,0),2);cv2.putText(bgr,f'depth={center[2]:.2f}m points={len(points)}',(5,20),cv2.FONT_HERSHEY_SIMPLEX,.4,(255,255,255),1);cv2.imwrite(str(self.out/f'detection_{stamp:08.2f}.png'),bgr);self.saved=stamp

def main():
    rclpy.init();n=ConeDetector()
    try:rclpy.spin(n)
    finally:n.log.close();n.destroy_node();rclpy.shutdown()
