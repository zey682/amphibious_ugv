#!/usr/bin/env python3
"""Advance reconnaissance waypoints using online SLAM and the Nav2 action.

Known scene start/route coordinates are transformed once using the initial map
TF. Navigation decisions use live map, scan, camera and odometry messages.
Gazebo ground-truth topics are never subscribed to by this coordinator.
"""
import hashlib
import json
import math
from pathlib import Path

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path as RosPath
from sensor_msgs.msg import Image, LaserScan
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener


def yaw(rotation):
    return math.atan2(2*(rotation.w*rotation.z+rotation.x*rotation.y), 1-2*(rotation.y*rotation.y+rotation.z*rotation.z))


def message_stamp(message):
    return message.header.stamp.sec+message.header.stamp.nanosec*1e-9


def route_points(manifest, spacing, final_x):
    source=[[float(value) for value in point[:2]] for point in manifest['mission_waypoints_world']]
    if len(source)<2 or spacing<=0 or not all(math.isfinite(v) for point in source for v in point):
        raise ValueError('Need a finite mission route and positive waypoint spacing')
    clipped=[source[0]]
    for a,b in zip(source,source[1:]):
        if a[0]<final_x<=b[0]:
            ratio=(final_x-a[0])/(b[0]-a[0]);clipped.append([final_x,a[1]+ratio*(b[1]-a[1])]);break
        clipped.append(b)
    dense=[clipped[0]]
    for a,b in zip(clipped,clipped[1:]):
        count=max(1,math.ceil(math.hypot(b[0]-a[0],b[1]-a[1])/spacing))
        for i in range(1,count+1):dense.append([a[0]+(b[0]-a[0])*i/count,a[1]+(b[1]-a[1])*i/count])
    # Checkpoints on open water force a boat to stop and rotate beside moving
    # debris. Keep entry/exit checkpoints and let Nav2 follow one continuous
    # measured-obstacle path across the water instead.
    water_min, water_max = manifest['water']['bounds'][:2]
    return [point for point in dense if not water_min+1.0 < point[0] < water_max+1.0]


class ReconMission(Node):
    def __init__(self):
        super().__init__('recon_mission')
        defaults={'global_frame':'odom','manifest':'/work/generated/mission_scene_manifest.json','output':'/evidence/06_连续任务/数据/新任务','autostart':False,'require_camera':True,'final_world_x':64.,'waypoint_spacing':5.,'land_speed_limit':.55,'water_speed_limit':.30,'sensor_timeout':1.,'sensor_failure_grace':.8,'startup_timeout':45.,'maximum_goal_seconds':180.,'maximum_retries':1,'maximum_start_displacement':.30}
        for name,value in defaults.items():self.declare_parameter(name,value)
        manifest=Path(self.get_parameter('manifest').value);self.manifest=json.loads(manifest.read_text());self.world_route=route_points(self.manifest,self.p('waypoint_spacing'),self.p('final_world_x'));self.out=Path(self.p('output'));self.out.mkdir(parents=True,exist_ok=True)
        if (self.out/'mission_events.jsonl').exists():raise RuntimeError('Choose a new output directory; mission_events.jsonl already exists')
        self.file=(self.out/'mission_events.jsonl').open('w');self.manifest_hash=hashlib.sha256(manifest.read_bytes()).hexdigest();(self.out/'mission_scene_manifest.json').write_text(json.dumps(self.manifest,ensure_ascii=False,indent=2))
        self.frame=self.p('global_frame');self.buffer=Buffer();self.listener=TransformListener(self.buffer,self);self.client=ActionClient(self,NavigateToPose,'navigate_to_pose');self.lifecycle=self.create_client(GetState,'/bt_navigator/get_state');self.emergency=self.create_client(SetBool,'/control/emergency_stop')
        self.clear_clients=[self.create_client(ClearEntireCostmap,topic) for topic in ['/local_costmap/clear_entirely_local_costmap','/global_costmap/clear_entirely_global_costmap']]
        self.status_pub=self.create_publisher(String,'/mission/state',10);self.speed_pub=self.create_publisher(SpeedLimit,'/speed_limit',10)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.route_pub=self.create_publisher(RosPath,'/mission/path',qos);self.visited_pub=self.create_publisher(RosPath,'/mission/visited_path',10);self.visited=RosPath();self.visited.header.frame_id=self.frame
        self.map=None;self.costmap=None;self.odom=None;self.last_messages={};self.message_counts={};self.scan_finite=0;self.submerged=0.;self.pose=None;self.transform=None;self.map_route=None;self.goal_handle=None;self.goal_pending=False;self.generation=0;self.index=1;self.completed=0;self.skipped=[];self.retries=0;self.retry_until=0.;self.goal_started=None;self.start_time=None;self.bad_since=None;self.armed=bool(self.p('autostart'));self.armed_at=None;self.paused=False;self.state='waiting_for_navigation' if self.armed else 'waiting_for_start';self.phase='initialization';self.last_phase=None;self.last_status=-1.;self.navigator_state=None;self.navigator_state_time=-1e9;self.query=None;self.last_query=-1e9;self.feedback=None;self.failure_reason=None
        self.create_subscription(OccupancyGrid,'/map',self.map_message,qos)
        self.create_subscription(OccupancyGrid,'/global_costmap/costmap',lambda m:setattr(self,'costmap',m),10)
        self.create_subscription(Odometry,'/odom',self.odometry,qos_profile_sensor_data)
        self.create_subscription(LaserScan,'/scan',self.scan,qos_profile_sensor_data)
        for topic in ['/depth_front/image','/depth_front/depth']:
            self.create_subscription(Image,topic,lambda message,t=topic:self.seen(t,message),qos_profile_sensor_data)
        self.create_service(Trigger,'/mission/start',self.start_service);self.create_service(Trigger,'/mission/cancel',self.cancel_service);self.create_service(SetBool,'/mission/hold',self.hold_service);self.create_timer(.1,self.tick)
        self.event('configured',manifest_sha256=self.manifest_hash,world_waypoints=len(self.world_route),final_world_xy=self.world_route[-1],autostart=self.armed,control_sources=['Nav2 action','GNSS/IMU odom/base TF','scan','RGB-D message readiness','IMU-assisted odometry'],camera_costmap_topics=['/vision/cone_points','/vision/obstacle_points'])

    def p(self,name):return self.get_parameter(name).value
    def now(self):return self.get_clock().now().nanoseconds*1e-9
    def event(self,event,**data):
        record={'t':self.now(),'event':event,**data};self.file.write(json.dumps(record,ensure_ascii=False)+'\n');self.file.flush();self.get_logger().info(json.dumps(record,ensure_ascii=False))
    def seen(self,topic,message):
        self.last_messages[topic]=message_stamp(message);self.message_counts[topic]=self.message_counts.get(topic,0)+1
    def map_message(self,message):
        self.map=message;self.last_messages['/map_receipt']=self.now();self.message_counts['/map']=self.message_counts.get('/map',0)+1
    def odometry(self,message):self.odom=message;self.seen('/odom',message)
    def scan(self,message):self.seen('/scan',message);self.scan_finite=sum(math.isfinite(value) and message.range_min<value<message.range_max for value in message.ranges)
    def age(self,topic):return max(0.,self.now()-self.last_messages[topic]) if topic in self.last_messages else None

    def query_lifecycle(self):
        now=self.now()
        if self.query is None and now-self.last_query>=.4 and self.lifecycle.service_is_ready():
            self.last_query=now;self.query=self.lifecycle.call_async(GetState.Request());self.query.add_done_callback(self.lifecycle_received)
    def lifecycle_received(self,future):
        self.query=None
        try:
            state=future.result().current_state
            if state.id!=self.navigator_state:self.event('navigator_lifecycle',state_id=state.id,label=state.label)
            self.navigator_state=state.id;self.navigator_state_time=self.now()
        except Exception as error:self.navigator_state=None;self.event('lifecycle_query_failed',detail=str(error))

    def readiness(self):
        reasons=[]
        if self.navigator_state!=3 or self.now()-self.navigator_state_time>1.5:reasons.append('navigator_not_active')
        if not self.client.server_is_ready():reasons.append('navigation_action_unavailable')
        if self.map is None or self.map.info.width==0:reasons.append('map_unavailable')
        elif self.age('/map_receipt')>5.:reasons.append('map_updates_stale')
        topics=['/scan','/odom']+(['/depth_front/image','/depth_front/depth'] if self.p('require_camera') else [])
        for topic in topics:
            age=self.age(topic)
            if age is None or age>self.p('sensor_timeout'):reasons.append(topic+'_stale')
        try:
            transform=self.buffer.lookup_transform(self.frame,'base_link',rclpy.time.Time());stamp=message_stamp(transform)
            if stamp>0 and self.now()-stamp>1.:reasons.append('map_tf_stale')
            self.pose=[transform.transform.translation.x,transform.transform.translation.y,yaw(transform.transform.rotation)];self.last_tf=transform
        except Exception:reasons.append('map_tf_unavailable')
        return reasons

    def initialize_route(self):
        if self.odom is not None:
            position=self.odom.pose.pose.position
            if math.hypot(position.x,position.y)>self.p('maximum_start_displacement'):
                self.fail('vehicle_moved_before_initial_route_alignment');return
        start=self.manifest['start_pose'];angle=self.pose[2]-float(start[5]);c,s=math.cos(angle),math.sin(angle);tx=self.pose[0]-c*float(start[0])+s*float(start[1]);ty=self.pose[1]-s*float(start[0])-c*float(start[1]);self.transform=[tx,ty,angle]
        self.map_route=[]
        for index,point in enumerate(self.world_route):
            other=self.world_route[min(index+1,len(self.world_route)-1)] if index<len(self.world_route)-1 else self.world_route[index-1]
            direction=math.atan2(other[1]-point[1],other[0]-point[0]) if index<len(self.world_route)-1 else math.atan2(point[1]-other[1],point[0]-other[0])
            self.map_route.append([tx+c*point[0]-s*point[1],ty+s*point[0]+c*point[1],direction+angle])
        self.start_time=self.now();path=RosPath();path.header.frame_id=self.frame;path.header.stamp=self.get_clock().now().to_msg()
        for x,y,heading in self.map_route:
            pose=PoseStamped();pose.header=path.header;pose.pose.position.x=x;pose.pose.position.y=y;pose.pose.orientation.z=math.sin(heading/2);pose.pose.orientation.w=math.cos(heading/2);path.poses.append(pose)
        self.route_pub.publish(path);(self.out/'mission_path.json').write_text(json.dumps({'manifest_sha256':self.manifest_hash,'alignment_time_s':self.now(),'navigation_frame':self.frame,'known_world_start_pose':start,'initial_navigation_pose':self.pose,'world_to_navigation_xyyaw':self.transform,'world_waypoints':self.world_route,'navigation_waypoints':self.map_route,'method':'Single initial TF alignment to known design start; no ground-truth feedback'},indent=2));self.event('route_aligned',initial_navigation_pose=self.pose,world_to_navigation_xyyaw=self.transform,waypoint_count=len(self.map_route));self.state='ready'

    def estimated_world_pose(self):
        if self.pose is None or self.transform is None:return None
        tx,ty,angle=self.transform;dx,dy=self.pose[0]-tx,self.pose[1]-ty;c,s=math.cos(angle),math.sin(angle)
        return [c*dx+s*dy,-s*dx+c*dy,self.pose[2]-angle]

    def update_phase(self):
        position=self.estimated_world_pose()
        if position is None:return
        x,y,_=position;minimum,maximum,ymin,ymax=self.manifest['water']['bounds']
        if minimum<=x<=maximum and ymin<=y<=ymax:self.phase='water'
        elif minimum-2<x<maximum+2:self.phase='shore_transition'
        elif x>=32:self.phase='city'
        else:self.phase='offroad'
        limit=min(.35,float(self.p('water_speed_limit'))) if self.phase in ['water','shore_transition'] else min(.55,float(self.p('land_speed_limit')))
        message=SpeedLimit();message.header.stamp=self.get_clock().now().to_msg();message.percentage=False;message.speed_limit=limit;self.speed_pub.publish(message)
        if self.phase!=self.last_phase:self.event('phase_changed',phase=self.phase,estimated_world_pose=position,speed_limit_m_s=limit);self.last_phase=self.phase

    def target_cost(self,index):
        if self.costmap is None or self.costmap.header.frame_id!=self.frame:return None
        info=self.costmap.info;x,y,_=self.map_route[index];angle=yaw(info.origin.orientation);dx,dy=x-info.origin.position.x,y-info.origin.position.y;c,s=math.cos(angle),math.sin(angle);ix=math.floor((c*dx+s*dy)/info.resolution);iy=math.floor((-s*dx+c*dy)/info.resolution)
        return int(self.costmap.data[iy*info.width+ix]) if 0<=ix<info.width and 0<=iy<info.height else None

    def send_goal(self):
        while self.index<len(self.map_route)-1 and (self.target_cost(self.index) or 0)>=99:
            self.event('occupied_intermediate_waypoint_skipped',index=self.index,measured_cost=self.target_cost(self.index),nominal_map_goal=self.map_route[self.index]);self.skipped.append(self.index);self.index+=1
        if self.index>=len(self.map_route):self.finish();return
        goal=NavigateToPose.Goal();goal.pose.header.frame_id=self.frame;goal.pose.header.stamp=self.get_clock().now().to_msg();x,y,heading=self.map_route[self.index];goal.pose.pose.position.x=x;goal.pose.pose.position.y=y;goal.pose.pose.orientation.z=math.sin(heading/2);goal.pose.pose.orientation.w=math.cos(heading/2);self.generation+=1;token=self.generation;self.goal_pending=True;self.goal_started=self.now();self.state='navigating';self.event('goal_sent',index=self.index,world_goal=self.world_route[self.index],map_goal=self.map_route[self.index],observed_goal_cost=self.target_cost(self.index),phase=self.phase)
        self.client.send_goal_async(goal,feedback_callback=lambda message,t=token:self.goal_feedback(t,message)).add_done_callback(lambda future,t=token:self.goal_accepted(t,future))
    def goal_feedback(self,token,message):
        if token==self.generation:self.feedback={'distance_remaining_m':message.feedback.distance_remaining,'recoveries':message.feedback.number_of_recoveries}
    def goal_accepted(self,token,future):
        try:
            handle=future.result()
            if token!=self.generation:
                if handle.accepted:handle.cancel_goal_async()
                return
            self.goal_pending=False;self.event('goal_response',index=self.index,accepted=handle.accepted)
            if not handle.accepted:self.goal_failed('goal_rejected');return
            self.goal_handle=handle;handle.get_result_async().add_done_callback(lambda result,t=token:self.goal_result(t,result))
        except Exception as error:
            if token==self.generation:self.goal_pending=False;self.goal_failed('goal_response_error:'+str(error))
    def goal_result(self,token,future):
        if token!=self.generation:return
        self.goal_handle=None;self.goal_pending=False
        try:status=future.result().status
        except Exception as error:self.goal_failed('goal_result_error:'+str(error));return
        self.event('goal_result',index=self.index,status=status,estimated_navigation_pose=self.pose)
        if status==4:
            self.completed+=1;self.index+=1;self.retries=0;self.goal_started=None;self.state='ready'
            if self.index>=len(self.map_route):self.finish()
        else:self.goal_failed('navigation_status_'+str(status))
    def goal_failed(self,reason):
        self.goal_handle=None;self.goal_pending=False
        if self.retries<int(self.p('maximum_retries')):
            self.retries+=1;self.retry_until=self.now()+3.;self.state='retry_wait';self.event('retry_scheduled',index=self.index,retry=self.retries,reason=reason)
            for client in self.clear_clients:
                if client.service_is_ready():client.call_async(ClearEntireCostmap.Request())
        else:self.fail(reason)
    def cancel_goal(self):
        self.generation+=1
        if self.goal_handle is not None:self.goal_handle.cancel_goal_async()
        self.goal_handle=None;self.goal_pending=False;self.goal_started=None
    def set_stop(self,enabled):
        if self.emergency.service_is_ready():
            future=self.emergency.call_async(SetBool.Request(data=enabled));future.add_done_callback(lambda f:self.stop_response(enabled,f))
        else:self.event('control_stop_service_unavailable',enabled=enabled)
    def stop_response(self,enabled,future):
        try:self.event('control_stop_response',enabled=enabled,success=future.result().success)
        except Exception as error:self.event('control_stop_response_failed',enabled=enabled,detail=str(error))
    def fail(self,reason):
        if self.state=='failed':return
        self.cancel_goal();self.state='failed';self.failure_reason=reason;self.set_stop(True);self.event('failed',reason=reason);self.save_summary()
    def finish(self):self.state='complete';self.event('complete',completed_goals=self.completed,estimated_navigation_pose=self.pose,estimated_world_pose=self.estimated_world_pose());self.save_summary()
    def save_summary(self):
        (self.out/'mission_summary.json').write_text(json.dumps({'state':self.state,'failure_reason':self.failure_reason,'elapsed_sim_seconds':self.now()-self.start_time if self.start_time is not None else None,'completed_goals':self.completed,'skipped_occupied_intermediate_waypoints':self.skipped,'world_route_points':len(self.world_route),'next_index':self.index,'final_navigation_pose_estimate':self.pose,'final_world_pose_estimate':self.estimated_world_pose(),'manifest_sha256':self.manifest_hash,'measurement_counts':self.message_counts,'position_source':'GNSS/IMU odom-to-base TF; world coordinate estimate from one initial alignment','ground_truth_used_for_control':False},indent=2))

    def start_service(self,request,response):
        if self.state in ['failed','complete']:response.success=False;response.message='Use a new output directory and fresh run after completion or failure';return response
        if self.armed:response.success=True;response.message='Mission is already armed';return response
        self.armed=True;self.armed_at=self.now();self.state='waiting_for_navigation';self.event('start_requested');response.success=True;response.message='Mission armed; waiting for fresh sensors, SLAM TF and active navigation';return response
    def cancel_service(self,request,response):self.fail('operator_cancel');response.success=True;response.message='Goal cancelled and control stop requested';return response
    def hold_service(self,request,response):
        if self.state in ['failed','complete']:response.success=False;response.message='Mission is already terminal';return response
        if self.paused==request.data:response.success=True;response.message='Hold state is already set';return response
        self.paused=request.data;self.cancel_goal();self.set_stop(request.data);self.state='paused' if request.data else ('ready' if self.map_route else 'waiting_for_navigation');self.event('hold_changed',paused=self.paused);response.success=True;response.message='Paused with control stop' if request.data else 'Resuming after new readiness checks';return response

    def tick(self):
        now=self.now();self.query_lifecycle();reasons=self.readiness()
        if self.armed and self.armed_at is None:self.armed_at=now
        if self.state not in ['failed','complete'] and self.armed and not self.paused:
            if reasons:
                if self.state=='navigating':
                    if self.bad_since is None:self.bad_since=now;self.event('navigation_data_wait',reasons=reasons)
                    if now-self.bad_since>self.p('sensor_failure_grace'):self.fail('navigation_inputs_stale:'+','.join(reasons))
                elif self.map_route is None and now-self.armed_at>self.p('startup_timeout'):self.fail('startup_timeout:'+','.join(reasons))
            else:
                self.bad_since=None
                if self.map_route is None:self.initialize_route()
                if self.state not in ['failed','complete']:
                    self.update_phase()
                    if self.state in ['ready','waiting_for_navigation'] or (self.state=='retry_wait' and now>=self.retry_until):self.send_goal()
                    elif self.state=='navigating' and self.goal_started is not None and now-self.goal_started>self.p('maximum_goal_seconds'):
                        self.cancel_goal();self.goal_failed('goal_time_limit')
        if now-self.last_status>=.5 or now<self.last_status:
            self.last_status=now;self.status_pub.publish(String(data=json.dumps({'t':now,'state':self.state,'phase':self.phase,'waypoint_index':self.index,'waypoint_count':len(self.world_route),'completed_goals':self.completed,'navigation_pose_estimate':self.pose,'world_pose_estimate':self.estimated_world_pose(),'readiness_wait':reasons,'sensor_ages_s':{topic:self.age(topic) for topic in ['/scan','/odom','/depth_front/image','/depth_front/depth']},'scan_finite_ranges':self.scan_finite,'nav2_feedback':self.feedback,'ground_truth_used_for_control':False})))
            if self.pose is not None:
                p=PoseStamped();p.header=self.last_tf.header;p.pose.position.x=self.pose[0];p.pose.position.y=self.pose[1];p.pose.orientation=self.last_tf.transform.rotation;self.visited.header.stamp=p.header.stamp;self.visited.poses.append(p)
                if len(self.visited.poses)>6000:self.visited.poses=self.visited.poses[-6000:]
                self.visited_pub.publish(self.visited)


def main():
    rclpy.init();node=ReconMission()
    try:rclpy.spin(node)
    finally:
        if rclpy.ok():node.cancel_goal()
        if node.state not in ['complete','failed']:node.state='interrupted'
        node.save_summary();node.file.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
