"""Arbitrate velocity sources and enforce a latched stop."""
import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import String
from std_srvs.srv import SetBool

class ControlManager(Node):
    def __init__(self):
        super().__init__('control_manager')
        self.declare_parameter('command_timeout',0.4)
        self.declare_parameter('max_linear_speed',0.8)
        self.declare_parameter('max_yaw_rate',0.7)
        self.inputs={};self.stopped=False;self.previous_time=0.0
        self.output=self.create_publisher(Twist,'/cmd_vel',10)
        self.status=self.create_publisher(String,'/control/source',10)
        for name in ['manual','navigation','line']:
            self.create_subscription(Twist,'/cmd_vel/'+name,lambda msg,n=name:self.receive(n,msg),10)
        self.create_service(SetBool,'/control/emergency_stop',self.emergency_stop)
        self.create_timer(0.05,self.update)
    def now(self):return self.get_clock().now().nanoseconds*1e-9
    def receive(self,name,msg):
        if not all(math.isfinite(v) for v in [msg.linear.x,msg.angular.z]):return
        self.inputs[name]=(self.now(),msg)
    def emergency_stop(self,request,response):
        self.stopped=request.data;self.inputs.clear()
        self.output.publish(Twist());response.success=True
        response.message='Stop latched' if self.stopped else 'Stop released; waiting for a new command'
        return response
    def update(self):
        now=self.now();out=Twist();source='timeout'
        if now<self.previous_time:self.inputs.clear()
        self.previous_time=now
        if self.stopped:source='emergency_stop'
        else:
            timeout=self.get_parameter('command_timeout').value
            for name in ['manual','navigation','line']:
                if name in self.inputs:
                    timestamp,msg=self.inputs[name]
                    if 0<=now-timestamp<=timeout:
                        vmax=self.get_parameter('max_linear_speed').value;wmax=self.get_parameter('max_yaw_rate').value
                        out.linear.x=max(-vmax,min(vmax,msg.linear.x));out.angular.z=max(-wmax,min(wmax,msg.angular.z));source=name;break
        self.output.publish(out);self.status.publish(String(data=source))
def main():
    rclpy.init();node=ControlManager()
    try:rclpy.spin(node)
    finally:node.output.publish(Twist());node.destroy_node();rclpy.shutdown()
