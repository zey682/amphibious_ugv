"""Measured-velocity feedback for left/right water thruster forces.

This node commands forces, never vehicle pose or velocity. Immersion and force
application at the physical thruster mounts remain in the water physics plugin.
"""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import Odometry
from std_msgs.msg import String


def compute_thrusters(target_v,target_r,measured_v,measured_r,enabled=True,
                      forward_gain=80.,turn_gain=75.,forward_feedforward=10.5,
                      turn_feedforward=22.5,maximum_force=100.):
    values=(target_v,target_r,measured_v,measured_r)
    if not enabled or not all(math.isfinite(value) for value in values):
        return {'enabled':False,'forward_n':0.,'turn_n':0.,'left_n':0.,'right_n':0.}
    forward=forward_gain*(target_v-measured_v)+forward_feedforward*target_v
    turn=turn_gain*(target_r-measured_r)+turn_feedforward*target_r
    bound=lambda value:max(-maximum_force,min(maximum_force,value))
    return {'enabled':True,'forward_n':forward,'turn_n':turn,
            'left_n':bound(forward-turn),'right_n':bound(forward+turn)}


class WaterActuator(Node):
    def __init__(self):
        super().__init__('water_actuator')
        defaults={'forward_gain':80.,'turn_gain':75.,'forward_feedforward':10.5,
                  'turn_feedforward':22.5,'maximum_force':100.,
                  'measurement_timeout':.5,'command_timeout':.5,'source_timeout':.5}
        for name,value in defaults.items():self.declare_parameter(name,value)
        self.target=None;self.measured=None;self.source='waiting';self.command_stamp=None
        self.measurement_stamp=None;self.source_stamp=None;self.previous_time=None
        self.force_pub=self.create_publisher(Vector3,'/actuators/thruster_forces',10)
        self.status_pub=self.create_publisher(String,'/actuators/status',10)
        self.create_subscription(Twist,'/cmd_vel',self.command,10)
        self.create_subscription(String,'/control/source',self.control_source,10)
        self.create_subscription(Odometry,'/odom',self.odometry,qos_profile_sensor_data)
        self.create_timer(.05,self.tick)

    def p(self,name):return self.get_parameter(name).value
    def now(self):return self.get_clock().now().nanoseconds*1e-9
    def command(self,message):
        values=(message.linear.x,message.angular.z)
        self.target=values if all(math.isfinite(value) for value in values) else None
        self.command_stamp=self.now()
    def control_source(self,message):self.source=message.data;self.source_stamp=self.now()
    def odometry(self,message):
        values=(message.twist.twist.linear.x,message.twist.twist.angular.z)
        self.measured=values if all(math.isfinite(value) for value in values) else None
        self.measurement_stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9
    def eligibility(self,now):
        reasons=[]
        if self.target is None:reasons.append('missing_or_invalid_command')
        if self.measured is None:reasons.append('missing_or_invalid_odometry')
        if self.source not in ['manual','navigation','line']:reasons.append('inactive_control_source:'+self.source)
        for name,stamp,timeout in [('command',self.command_stamp,self.p('command_timeout')),
                                   ('odometry',self.measurement_stamp,self.p('measurement_timeout')),
                                   ('source',self.source_stamp,self.p('source_timeout'))]:
            if stamp is None or not -.1<=now-stamp<=timeout:reasons.append(name+'_stale')
        return reasons
    def tick(self):
        now=self.now()
        if self.previous_time is not None and now<self.previous_time:
            self.target=self.measured=None;self.command_stamp=self.measurement_stamp=self.source_stamp=None;self.source='clock_reset'
        self.previous_time=now;reasons=self.eligibility(now)
        target=self.target or (0.,0.);measured=self.measured or (0.,0.)
        forces=compute_thrusters(*target,*measured,enabled=not reasons,
            **{name:self.p(name) for name in ['forward_gain','turn_gain','forward_feedforward','turn_feedforward','maximum_force']})
        message=Vector3();message.x=float(forces['left_n']);message.y=float(forces['right_n']);message.z=1. if forces['enabled'] else 0.;self.force_pub.publish(message)
        self.status_pub.publish(String(data=json.dumps({'t':now,'control_source':self.source,
            'target_body_v_m_s':target[0],'target_yaw_rate_rad_s':target[1],
            'measured_body_v_m_s':measured[0],'measured_yaw_rate_rad_s':measured[1],
            'measurement_source':'/odom GNSS-assisted velocity and IMU angular velocity',
            'command_age_s':now-self.command_stamp if self.command_stamp is not None else None,
            'measurement_age_s':now-self.measurement_stamp if self.measurement_stamp is not None else None,
            'source_age_s':now-self.source_stamp if self.source_stamp is not None else None,
            'disabled_reasons':reasons,**forces})))


def main():
    rclpy.init();node=WaterActuator()
    try:rclpy.spin(node)
    finally:
        if rclpy.ok():node.force_pub.publish(Vector3())
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
