"""Pause line tracking only after a measured cone reaches the Nav2 costmap."""
import json,math
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool,String
from tf2_ros import Buffer,TransformListener
import tf2_geometry_msgs

class AvoidanceTask(Node):
    def __init__(self):
        super().__init__('avoidance_task');self.declare_parameter('output','/evidence/08_视觉闭环/数据/视觉开启01');self.out=Path(self.get_parameter('output').value);self.out.mkdir(parents=True,exist_ok=True)
        self.log=(self.out/'navigation_events.jsonl').open('w');self.map=None;self.point=None;self.state='line';self.sent=False;self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.hold=self.create_publisher(Bool,'/line/hold',10);self.status=self.create_publisher(String,'/avoidance/state',10);self.client=ActionClient(self,NavigateToPose,'navigate_to_pose')
        self.ready=False;self.create_subscription(Bool,'/line/ready',lambda m:setattr(self,'ready',m.data),10)
        self.create_subscription(OccupancyGrid,'/global_costmap/costmap',lambda m:setattr(self,'map',m),10);self.create_subscription(PointStamped,'/vision/cone_center',lambda m:setattr(self,'point',m),10);self.create_timer(.1,self.tick)
    def event(self,**data):data['t']=self.get_clock().now().nanoseconds*1e-9;self.log.write(json.dumps(data)+'\n');self.log.flush();self.get_logger().info(json.dumps(data))
    def tick(self):
        if self.point is not None and not self.sent:
            self.state='waiting_for_costmap';cost=None
            try:
                p=self.buffer.transform(self.point,'map',timeout=rclpy.duration.Duration(seconds=.02))
                if self.map:
                    info=self.map.info;x=int((p.point.x-info.origin.position.x)/info.resolution);y=int((p.point.y-info.origin.position.y)/info.resolution)
                    if 0<=x<info.width and 0<=y<info.height:cost=self.map.data[y*info.width+x]
                if cost is not None and cost>=99 and self.ready and self.client.server_is_ready():
                    goal=NavigateToPose.Goal();goal.pose.header.frame_id='map';goal.pose.header.stamp=self.get_clock().now().to_msg();goal.pose.pose.position.x=3.68;goal.pose.pose.position.y=2.44;goal.pose.pose.orientation.z=math.sin(1.17/2);goal.pose.pose.orientation.w=math.cos(1.17/2)
                    self.sent=True;self.state='navigating';self.event(event='goal_sent',observed_cost=cost,cone_map=[p.point.x,p.point.y],goal_map=[3.68,2.44,1.17]);self.client.send_goal_async(goal).add_done_callback(self.accepted)
            except Exception:pass
        self.hold.publish(Bool(data=self.state in ['waiting_for_costmap','navigating','failed']));self.status.publish(String(data=self.state))
    def accepted(self,future):
        handle=future.result();self.event(event='goal_response',accepted=handle.accepted)
        if handle.accepted:handle.get_result_async().add_done_callback(self.finished)
        else:self.state='failed'
    def finished(self,future):
        result=future.result();self.state='rejoined' if result.status==4 else 'failed';self.event(event='goal_result',status=result.status,state=self.state)
        (self.out/'navigation_summary.json').write_text(json.dumps({'status':result.status,'state':self.state},indent=2))
def main():
    rclpy.init();n=AvoidanceTask()
    try:rclpy.spin(n)
    finally:n.hold.publish(Bool(data=True));n.log.close();n.destroy_node();rclpy.shutdown()
