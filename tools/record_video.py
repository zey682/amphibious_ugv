"""Record actual Gazebo camera pixels with a simulation-time video timeline."""
import argparse,csv,json,signal,time
from pathlib import Path
import cv2,numpy as np,rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
p=argparse.ArgumentParser();p.add_argument('output');p.add_argument('--topic',default='/video/third_person');p.add_argument('--seconds',type=float,default=600);p.add_argument('--fps',type=float,default=12);a=p.parse_args();out=Path(a.output);out.mkdir(parents=True,exist_ok=True)
if (out/'原始连续录像.mp4').exists():raise SystemExit('Use a new recording directory')
rclpy.init();n=Node('mission_video_recorder');video=None;first=None;last=None;frame=None;index=0;received=0;gaps=[];interrupted=[False]
f=(out/'video_timestamps.csv').open('w');wr=csv.writer(f);wr.writerow(['received_frame','header_stamp_s','encoded_frames'])
def stop(signum,stack):interrupted[0]=True
signal.signal(signal.SIGINT,stop);signal.signal(signal.SIGTERM,stop)
def image(m):
 global video,first,last,frame,index,received
 stamp=m.header.stamp.sec+m.header.stamp.nanosec*1e-9
 if m.encoding not in ['rgb8','bgr8']:return
 data=np.frombuffer(m.data,np.uint8).reshape(m.height,m.step)[:,:m.width*3].reshape(m.height,m.width,3)
 bgr=cv2.cvtColor(data,cv2.COLOR_RGB2BGR) if m.encoding=='rgb8' else data
 if first is None:
  first=stamp;video=cv2.VideoWriter(str(out/'原始连续录像.mp4'),cv2.VideoWriter_fourcc(*'mp4v'),a.fps,(m.width,m.height));frame=bgr.copy();cv2.imwrite(str(out/'首帧.png'),bgr)
  if not video.isOpened():raise RuntimeError('Video writer did not open')
 if last is not None and stamp<last:raise RuntimeError('Simulation time moved backwards during recording')
 if last is not None and stamp-last>2/a.fps:gaps.append({'after_s':last,'before_s':stamp})
 target=int(round((stamp-first)*a.fps))
 while index<target:video.write(frame);index+=1
 frame=bgr.copy();last=stamp;received+=1;wr.writerow([received,stamp,index]);f.flush()
 if received%60==1:cv2.imwrite(str(out/f'过程_{stamp:09.2f}.jpg'),bgr)
n.create_subscription(Image,a.topic,image,qos_profile_sensor_data);started=time.monotonic()
try:
 while not interrupted[0] and time.monotonic()-started<a.seconds:rclpy.spin_once(n,timeout_sec=.05)
finally:
 if video is not None:video.write(frame);index+=1;video.release();cv2.imwrite(str(out/'末帧.png'),frame)
 f.close();(out/'video_metadata.json').write_text(json.dumps({'topic':a.topic,'source':'Actual Gazebo RGB camera pixels, no synthetic frames or changed positions','received_images':received,'encoded_frames':index,'fps':a.fps,'first_header_s':first,'last_header_s':last,'duration_s':index/a.fps,'gaps':gaps,'gap_handling':'Hold previous actual frame to preserve elapsed simulation time','wall_seconds':time.monotonic()-started},ensure_ascii=False,indent=2));n.destroy_node();rclpy.shutdown()
