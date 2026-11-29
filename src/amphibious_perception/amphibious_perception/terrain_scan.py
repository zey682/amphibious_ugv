"""Build a gravity-level planar scan after removing locally continuous terrain.

Input points use the actual lidar message and timestamped TF. Grid minima and
neighbor continuity estimate terrain; no world elevation or scene labels enter
this processing path.
"""
import json
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header, String
from tf2_ros import Buffer, TransformListener


def rotation_matrix(rotation):
    x,y,z,w=rotation.x,rotation.y,rotation.z,rotation.w
    norm=math.sqrt(x*x+y*y+z*z+w*w)
    if not math.isfinite(norm) or norm<1e-8:raise ValueError('Invalid lidar TF quaternion')
    x,y,z,w=x/norm,y/norm,z/norm,w/norm
    return np.array([[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
                     [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
                     [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]])


def terrain_obstacles(points,cell_size=.55,min_height=.15,max_height=2.,ground_clearance=.18,
                      maximum_ground_slope=.35,neighbor_steps=4,range_min=1.05,range_max=27.):
    """Return measured obstacle points plus grid statistics.

    Min-plus neighbor propagation supplies a lower terrain envelope in shadowed
    cells. Its per-meter slope bound allows ramps to rise without treating each
    raised cell as a wall. A detached thin return with no ground neighbors is
    retained conservatively instead of silently calling it ground.
    """
    points=np.asarray(points,dtype=np.float64).reshape(-1,3)
    finite=np.all(np.isfinite(points),axis=1);clean=points[finite];distance=np.hypot(clean[:,0],clean[:,1]);keep=(distance>=range_min)&(distance<=range_max)&(clean[:,2]>=-3.)&(clean[:,2]<=max_height)
    clean=clean[keep]
    statistics={'input_points':len(points),'finite_points':int(finite.sum()),'range_and_height_points':len(clean)}
    if not len(clean):return clean.astype(np.float32),{**statistics,'obstacle_points':0,'removed_terrain_points':0,'grid_cells':0,'isolated_thin_points':0}
    width=math.ceil(2*range_max/cell_size)+1;ix=np.floor((clean[:,0]+range_max)/cell_size).astype(np.int64);iy=np.floor((clean[:,1]+range_max)/cell_size).astype(np.int64);keys=iy*width+ix;size=width*width
    minimum=np.full(size,np.inf);maximum=np.full(size,-np.inf);np.minimum.at(minimum,keys,clean[:,2]);np.maximum.at(maximum,keys,clean[:,2]);count=np.bincount(keys,minlength=size);observed=count.reshape(width,width)>0;envelope=minimum.reshape(width,width).copy();neighbor_count=np.zeros_like(envelope,dtype=np.int16)
    shifts=[(-1,0),(1,0),(0,-1),(0,1),(-1,-1),(-1,1),(1,-1),(1,1)]
    for dy,dx in shifts:
        moved=np.roll(observed,(dy,dx),(0,1));
        if dy<0:moved[dy:,:]=False
        elif dy>0:moved[:dy,:]=False
        if dx<0:moved[:,dx:]=False
        elif dx>0:moved[:,:dx]=False
        neighbor_count+=moved
    for _ in range(int(neighbor_steps)):
        updated=envelope.copy()
        for dy,dx in shifts:
            moved=np.roll(envelope,(dy,dx),(0,1))
            if dy<0:moved[dy:,:]=np.inf
            elif dy>0:moved[:dy,:]=np.inf
            if dx<0:moved[:,dx:]=np.inf
            elif dx>0:moved[:,:dx]=np.inf
            updated=np.minimum(updated,moved+maximum_ground_slope*cell_size*math.hypot(dx,dy))
        envelope=updated
    local_ground=envelope.reshape(-1)[keys];height_above=clean[:,2]-local_ground
    spread=maximum[keys]-minimum[keys]
    isolated=(count[keys]>=3)&(neighbor_count.reshape(-1)[keys]<=1)&(spread<.12)&(minimum[keys]>=min_height)
    selected=(clean[:,2]>=min_height)&(clean[:,2]<=max_height)&((height_above>=ground_clearance)|isolated)
    obstacles=clean[selected].astype(np.float32)
    statistics.update(obstacle_points=len(obstacles),removed_terrain_points=int(len(clean)-selected.sum()),grid_cells=int(observed.sum()),isolated_thin_points=int((selected&isolated).sum()),cell_size_m=cell_size,ground_clearance_m=ground_clearance,maximum_ground_slope=maximum_ground_slope,neighbor_steps=int(neighbor_steps))
    return obstacles,statistics


class TerrainScan(Node):
    def __init__(self):
        super().__init__('terrain_scan')
        for name,value in [('target_frame','base_stabilized'),('cell_size',.55),('min_height',.15),('max_height',2.),('ground_clearance',.18),('maximum_ground_slope',.35),('neighbor_steps',4),('range_min',1.05),('range_max',27.),('angle_samples',360)]:self.declare_parameter(name,value)
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self);self.pending=None;self.sequence=0;self.processed=-1;self.last_stamp=None;self.last_diagnostic=-1.;self.waiting_tf=0
        self.scan=self.create_publisher(LaserScan,'/scan',qos_profile_sensor_data);self.debug=self.create_publisher(PointCloud2,'/perception/terrain_obstacles',qos_profile_sensor_data);self.status=self.create_publisher(String,'/perception/terrain_scan_status',10)
        self.create_subscription(PointCloud2,'/lidar/points',self.receive,QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT));self.create_timer(.02,self.process)
    def p(self,name):return self.get_parameter(name).value
    def receive(self,message):self.sequence+=1;self.pending=(self.sequence,message)
    def process(self):
        if self.pending is None or self.pending[0]==self.processed:return
        sequence,message=self.pending;stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9;now=self.get_clock().now().nanoseconds*1e-9
        try:transform=self.buffer.lookup_transform(self.p('target_frame'),message.header.frame_id,rclpy.time.Time.from_msg(message.header.stamp))
        except Exception as error:
            self.waiting_tf+=1
            if now-self.last_diagnostic>=1.:
                self.status.publish(String(data=json.dumps({'state':'waiting_for_timestamped_tf','cloud_stamp_s':stamp,'source_frame':message.header.frame_id,'target_frame':self.p('target_frame'),'detail':str(error)})));self.last_diagnostic=now
            if now-stamp>.8:self.processed=sequence
            return
        began=time.monotonic()
        try:
            raw=point_cloud2.read_points_numpy(message,field_names=('x','y','z'),skip_nans=False).reshape(-1,3)
            rotation=rotation_matrix(transform.transform.rotation);translation=transform.transform.translation
            level=raw@rotation.T+np.array([translation.x,translation.y,translation.z]);points,statistics=terrain_obstacles(level,**{name:self.p(name) for name in ['cell_size','min_height','max_height','ground_clearance','maximum_ground_slope','neighbor_steps','range_min','range_max']})
            samples=int(self.p('angle_samples'));increment=2*math.pi/samples;ranges=np.full(samples,np.inf,dtype=np.float32)
            if len(points):
                angle=np.arctan2(points[:,1],points[:,0]);index=np.rint((angle+math.pi)/increment).astype(np.int64)%samples;distance=np.hypot(points[:,0],points[:,1]);np.minimum.at(ranges,index,distance)
            scan=LaserScan();scan.header.stamp=message.header.stamp;scan.header.frame_id=self.p('target_frame');scan.angle_min=-math.pi;scan.angle_max=-math.pi+(samples-1)*increment;scan.angle_increment=increment;scan.time_increment=0.;scan.scan_time=float(stamp-self.last_stamp) if self.last_stamp is not None and 0<stamp-self.last_stamp<2 else .2;scan.range_min=float(self.p('range_min'));scan.range_max=float(self.p('range_max'));scan.ranges=ranges.tolist();self.scan.publish(scan)
            header=Header();header.stamp=message.header.stamp;header.frame_id=self.p('target_frame');self.debug.publish(point_cloud2.create_cloud_xyz32(header,points));self.last_stamp=stamp;self.processed=sequence
            self.status.publish(String(data=json.dumps({'state':'published','stamp_s':stamp,'source_frame':message.header.frame_id,'scan_frame':self.p('target_frame'),'finite_scan_bins':int(np.isfinite(ranges).sum()),'processing_wall_seconds':time.monotonic()-began,'tf_wait_attempts':self.waiting_tf,**statistics})))
        except Exception as error:
            self.processed=sequence;self.status.publish(String(data=json.dumps({'state':'processing_failed','stamp_s':stamp,'detail':str(error)})));self.get_logger().error(str(error))


def main():
    rclpy.init();node=TerrainScan()
    try:rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
