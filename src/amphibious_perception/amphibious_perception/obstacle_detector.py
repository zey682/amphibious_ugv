"""Project measured RGB-D floating debris and orange markers into a costmap cloud."""
import json,math
from pathlib import Path
import cv2,numpy as np,rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo,PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer,TransformListener

class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')
        self.declare_parameter('output','/evidence/06_连续任务/数据/任务运行')
        self.out=Path(self.get_parameter('output').value);self.out.mkdir(parents=True,exist_ok=True)
        self.log=(self.out/'visual_observations.jsonl').open('w');self.last_saved=-10.;self.k=None;self.rgb=None;self.rgb_stamp=None;self.color_frames={};self.depth_frames={};self.last_processed=-1.
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.cloud=self.create_publisher(PointCloud2,'/vision/obstacle_points',10)
        self.debug=self.create_publisher(Image,'/vision/obstacle_debug',10);self.status=self.create_publisher(String,'/vision/obstacle_status',10)
        self.create_subscription(CameraInfo,'/depth_front/camera_info',lambda m:setattr(self,'k',m.k),qos_profile_sensor_data)
        self.create_subscription(Image,'/depth_front/image',self.color,qos_profile_sensor_data)
        self.create_subscription(Image,'/depth_front/depth',self.depth_cb,qos_profile_sensor_data)
    @staticmethod
    def stamp(m):return m.header.stamp.sec+m.header.stamp.nanosec*1e-9
    def color(self,m):
        a=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3)
        stamp=self.stamp(m);self.color_frames[stamp]=cv2.cvtColor(a,cv2.COLOR_BGR2RGB) if m.encoding=='bgr8' else a.copy();self.process_pairs()
    def depth_cb(self,m):
        self.depth_frames[self.stamp(m)]=m;self.process_pairs()
    def process_pairs(self):
        if not self.color_frames or not self.depth_frames:return
        for stamp in sorted(self.depth_frames):
            if stamp<=self.last_processed:continue
            color_stamp=min(self.color_frames,key=lambda t:abs(t-stamp))
            if abs(stamp-color_stamp)>.03:continue
            self.rgb=self.color_frames[color_stamp];self.rgb_stamp=color_stamp
            self.depth(self.depth_frames[stamp]);self.last_processed=stamp
        self.color_frames={t:m for t,m in self.color_frames.items() if t>self.last_processed-.03}
        self.depth_frames={t:m for t,m in self.depth_frames.items() if t>self.last_processed}
        for cache in [self.color_frames,self.depth_frames]:
            while len(cache)>8:cache.pop(min(cache))
    def depth(self,m):
        stamp=self.stamp(m)
        if self.k is None or self.rgb is None or abs(stamp-self.rgb_stamp)>.03 or m.encoding!='32FC1':return
        d=np.frombuffer(m.data,np.float32).reshape(m.height,m.step//4)[:,:m.width]
        if d.shape!=self.rgb.shape[:2]:return
        try:t=self.buffer.lookup_transform('base_link',m.header.frame_id,rclpy.time.Time())
        except Exception:return
        q=t.transform.rotation;p=t.transform.translation
        rot=np.array([[1-2*(q.y*q.y+q.z*q.z),2*(q.x*q.y-q.z*q.w),2*(q.x*q.z+q.y*q.w)],[2*(q.x*q.y+q.z*q.w),1-2*(q.x*q.x+q.z*q.z),2*(q.y*q.z-q.x*q.w)],[2*(q.x*q.z-q.y*q.w),2*(q.y*q.z+q.x*q.w),1-2*(q.x*q.x+q.y*q.y)]])
        hsv=cv2.cvtColor(self.rgb,cv2.COLOR_RGB2HSV)
        brown=cv2.inRange(hsv,np.array([3,45,25]),np.array([36,255,205]))
        orange=cv2.inRange(hsv,np.array([0,110,90]),np.array([25,255,255]))
        mask=cv2.bitwise_or(brown,orange)
        n,labels,stats,centers=cv2.connectedComponentsWithStats(mask)
        points=[];objects=[];display=cv2.cvtColor(self.rgb,cv2.COLOR_RGB2BGR)
        for i in range(1,n):
            x,y,w,h,area=map(int,stats[i])
            if area<10:continue
            rows,cols=np.nonzero(labels==i);depth=d[rows,cols]
            good=np.isfinite(depth)&(depth>.30)&(depth<8)
            rows,cols,depth=rows[good],cols[good],depth[good]
            if len(depth)<8:continue
            xyz=np.column_stack(((cols-self.k[2])*depth/self.k[0],(rows-self.k[5])*depth/self.k[4],depth))
            base=xyz@rot.T+np.array([p.x,p.y,p.z])
            # Exclude the hull, near-ground soil and the visible water surface.
            # No world coordinates or simulated object names enter this decision.
            keep=(base[:,0]>.65)&(base[:,2]>.30)&(base[:,2]<1.6)&(abs(base[:,1])<4)
            selected=xyz[keep]
            if len(selected)<8:continue
            selected=selected[::max(1,len(selected)//250)]
            extent=np.ptp(base[keep],axis=0)
            if extent[0]>4 or extent[1]>4 or extent[2]<.10:continue
            points.extend(selected.tolist())
            orange_share=float(np.count_nonzero(orange[rows[keep],cols[keep]]))/int(np.count_nonzero(keep))
            label='orange marker' if orange_share>.55 else 'brown debris candidate'
            objects.append({'label':label,'bbox':[x,y,w,h],'pixel_support':int(np.count_nonzero(keep)),'median_depth_m':float(np.median(depth[keep])),'base_extent_m':extent.tolist()})
            cv2.rectangle(display,(x,y),(x+w,y+h),(0,255,255),1);cv2.putText(display,f'{label} {np.median(depth[keep]):.1f}m',(x,max(12,y-4)),cv2.FONT_HERSHEY_SIMPLEX,.32,(0,255,255),1)
        cloud=point_cloud2.create_cloud_xyz32(m.header,points);self.cloud.publish(cloud)
        result={'t':stamp,'objects':objects,'points':len(points),'rgb_depth_skew_s':abs(stamp-self.rgb_stamp),'method':'HSV connected regions, actual RGB-D depth and mounting TF; heuristic classes, no trained neural network'}
        self.log.write(json.dumps(result)+'\n');self.log.flush();self.status.publish(String(data=json.dumps(result)))
        im=Image();im.header=m.header;im.height=m.height;im.width=m.width;im.encoding='bgr8';im.step=m.width*3;im.data=display.tobytes();self.debug.publish(im)
        if stamp-self.last_saved>=5:
            cv2.imwrite(str(self.out/f'视觉_{stamp:09.2f}.png'),display);self.last_saved=stamp
            raw=self.out/'原始RGBD';raw.mkdir(exist_ok=True);cv2.imwrite(str(raw/f'rgb_{stamp:09.2f}.png'),cv2.cvtColor(self.rgb,cv2.COLOR_RGB2BGR));np.save(raw/f'depth_{stamp:09.2f}.npy',d)
            (raw/'camera_info.json').write_text(json.dumps({'k':list(self.k),'optical_frame':m.header.frame_id,'base_from_optical_translation':[p.x,p.y,p.z],'base_from_optical_quaternion':[q.x,q.y,q.z,q.w]}))

def main():
    rclpy.init();node=ObstacleDetector()
    try:rclpy.spin(node)
    finally:
        node.log.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
