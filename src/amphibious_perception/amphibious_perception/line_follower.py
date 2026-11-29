"""Ground-plane camera tracking; localization is used only for lap completion."""
import csv,json,math
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry,Path as RosPath
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String,Float64,Bool
from tf2_ros import Buffer,TransformListener

def yaw(q):return math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
def wrap(a):return math.atan2(math.sin(a),math.cos(a))
class LineFollower(Node):
    def __init__(self):
        super().__init__('line_follower')
        for name,value in [('speed',0.45),('lookahead',1.7),('output','/evidence/07_城区巡线返回/数据/自主巡线'),('stop_after_lap',True),('localization_source','GNSS/IMU odometry'),('completion_frame','odom')]:self.declare_parameter(name,value)
        self.out=Path(self.get_parameter('output').value);self.out.mkdir(parents=True,exist_ok=True)
        self.file=(self.out/'telemetry.csv').open('w');self.csv=csv.writer(self.file);self.csv.writerow(['t','x','y','z','yaw','u','v','r','line_y_m','cmd_v','cmd_w','localization_x','localization_y','return_distance','return_yaw','state'])
        self.hold=False;self.create_subscription(Bool,'/line/hold',lambda m:setattr(self,'hold',m.data),10)
        self.k=None;self.truth=None;self.start=None;self.prev=None;self.distance=0.;self.start_time=None;self.last_frame=-1.;self.last_image=0.;self.cmd=Twist();self.state='waiting';self.error=float('nan');self.saved=False;self.lost_frames=0
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.ready=self.create_publisher(Bool,'/line/ready',10)
        self.debug=self.create_publisher(Image,'/line/debug_image',10)
        self.pub=self.create_publisher(Twist,'/cmd_vel/line',10);self.status=self.create_publisher(String,'/line/state',10);self.error_pub=self.create_publisher(Float64,'/line/error',10);self.path_pub=self.create_publisher(RosPath,'/trajectory',10);self.path=RosPath();self.path.header.frame_id=self.get_parameter('completion_frame').value
        self.create_subscription(CameraInfo,'/rgb_0/camera_info',lambda m:setattr(self,'k',m.k),qos_profile_sensor_data)
        self.create_subscription(Image,'/rgb_0/image',self.image,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/ground_truth/odom',lambda m:setattr(self,'truth',m),qos_profile_sensor_data)
        self.create_timer(.05,self.tick)
    def now(self):return self.get_clock().now().nanoseconds*1e-9
    def image(self,msg):
        if self.k is None or self.state=='complete':return
        self.last_image=self.now()
        rgb=np.frombuffer(msg.data,np.uint8).reshape(msg.height,msg.width,3);hsv=cv2.cvtColor(rgb,cv2.COLOR_RGB2HSV)
        mask=cv2.inRange(hsv,np.array([18,100,90]),np.array([40,255,255]));rows,cols=np.nonzero(mask)
        # Camera optical rays and mounting geometry come from the actual TF tree.
        # Intersect rays with the flat land plane z=0 expressed in base_link.
        try:
            transform=self.buffer.lookup_transform('base_link',msg.header.frame_id,rclpy.time.Time())
        except Exception:
            self.cmd=Twist();self.state='waiting_for_camera_tf';return
        q=transform.transform.rotation;tx=transform.transform.translation
        rotation=np.array([
            [1-2*(q.y*q.y+q.z*q.z),2*(q.x*q.y-q.z*q.w),2*(q.x*q.z+q.y*q.w)],
            [2*(q.x*q.y+q.z*q.w),1-2*(q.x*q.x+q.z*q.z),2*(q.y*q.z-q.x*q.w)],
            [2*(q.x*q.z-q.y*q.w),2*(q.y*q.z+q.x*q.w),1-2*(q.x*q.x+q.y*q.y)]])
        u=(cols-self.k[2])/self.k[0];v=(rows-self.k[5])/self.k[4]
        rays=rotation@np.vstack((u,v,np.ones_like(u)))
        dx,dz=rays[0],rays[2]
        distance=-tx.z/np.minimum(dz,-1e-6)
        x=tx.x+distance*dx;y=tx.y+distance*rays[1]
        valid=(dz<-.05)&(x>.85)&(x<3.5)&(np.abs(y)<2.0)
        x=x[valid];y=y[valid];self.cmd=Twist()
        if len(x)>12:
            look=self.get_parameter('lookahead').value
            selected=np.abs(x-look)<.3
            if np.count_nonzero(selected)>4:
                target_y=float(np.median(y[selected]));target_x=float(np.median(x[selected]));self.error=target_y
                speed=self.get_parameter('speed').value
                curvature=2*target_y/(target_x**2+target_y**2)
                self.cmd.linear.x=float(speed);self.cmd.angular.z=float(np.clip(speed*curvature,-.65,.65));self.state='tracking'
            else:self.state='line_lost';self.lost_frames+=1
        else:self.state='line_lost';self.lost_frames+=1
        bgr=cv2.cvtColor(rgb,cv2.COLOR_RGB2BGR);bgr[mask>0]=(0,255,0)
        cv2.putText(bgr,f'{self.state} y={self.error:.2f}m w={self.cmd.angular.z:.2f}',(5,20),cv2.FONT_HERSHEY_SIMPLEX,.4,(255,255,255),1)
        annotated=Image();annotated.header=msg.header;annotated.height=msg.height;annotated.width=msg.width;annotated.encoding='bgr8';annotated.is_bigendian=False;annotated.step=msg.width*3;annotated.data=bgr.tobytes();self.debug.publish(annotated)
        if self.now()-self.last_frame>=5:
            cv2.imwrite(str(self.out/f'camera_{self.now():08.2f}.png'),bgr);self.last_frame=self.now()
    def tick(self):
        now=self.now();mx=my=angle=rd=ry=float('nan')
        try:
            tf=self.buffer.lookup_transform(self.get_parameter('completion_frame').value,'base_link',rclpy.time.Time());mx=tf.transform.translation.x;my=tf.transform.translation.y;angle=yaw(tf.transform.rotation)
            if self.start is None:self.start=(mx,my,angle);self.start_time=now
            if self.prev is not None:self.distance+=math.hypot(mx-self.prev[0],my-self.prev[1])
            self.prev=(mx,my)
            pose=PoseStamped();pose.header=tf.header;pose.pose.position.x=mx;pose.pose.position.y=my;pose.pose.orientation=tf.transform.rotation
            self.path.header.stamp=self.get_clock().now().to_msg();self.path.poses.append(pose)
            if len(self.path.poses)%10==0:self.path_pub.publish(self.path)
            if self.start:
                rd=math.hypot(mx-self.start[0],my-self.start[1]);ry=abs(wrap(angle-self.start[2]))
                if self.get_parameter('stop_after_lap').value and self.distance>20 and rd<.30 and ry<math.radians(15):self.state='complete'
        except Exception:pass
        if now-self.last_image>.6 and self.state!='complete':self.cmd=Twist();self.state='image_timeout'
        if self.state=='complete':
            self.cmd=Twist()
            if not self.saved:
                result={'state':self.state,'elapsed_sim_seconds':now-(self.start_time or now),'localization_return_distance_m':rd,'localization_return_yaw_rad':ry,'localized_distance_m':self.distance,'lost_frames':self.lost_frames,'control_source':'rgb_0 ground-plane projection','completion_source':self.get_parameter('localization_source').value+' '+self.get_parameter('completion_frame').value+'-to-base transform'}
                (self.out/'summary.json').write_text(json.dumps(result,indent=2));self.file.flush();self.saved=True;self.get_logger().info(json.dumps(result))
        if self.start is None:self.cmd=Twist();self.state='waiting_for_map'
        if self.hold:self.cmd=Twist();self.state='navigation_hold'
        self.ready.publish(Bool(data=self.start is not None))
        self.pub.publish(self.cmd);self.status.publish(String(data=self.state));self.error_pub.publish(Float64(data=float(self.error)))
        if self.truth:
            p=self.truth.pose.pose;t=self.truth.twist.twist
            self.csv.writerow([now,p.position.x,p.position.y,p.position.z,yaw(p.orientation),t.linear.x,t.linear.y,t.angular.z,self.error,self.cmd.linear.x,self.cmd.angular.z,mx,my,rd,ry,self.state])
            if int(now*20)%20==0:self.file.flush()

def main():
    rclpy.init();node=LineFollower()
    try:rclpy.spin(node)
    finally:node.pub.publish(Twist());node.file.close();node.destroy_node();rclpy.shutdown()
