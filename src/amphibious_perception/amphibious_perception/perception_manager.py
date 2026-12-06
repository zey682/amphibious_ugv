"""Coordinate perception nodes and publish aggregated readiness status."""
import json
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool


class PerceptionManager(Node):
    """Supervise lidar terrain filtering, RGB-D obstacle/cone vision, and line mode."""

    def __init__(self):
        super().__init__('perception_manager')
        self.declare_parameter('mode', 'mission')
        self.declare_parameter('stream_timeout', 2.0)
        self.mode = self.get_parameter('mode').value
        self.last_seen = {}
        self.cone_seen = False

        self.ready_pub = self.create_publisher(Bool, '/perception/ready', 10)
        self.status_pub = self.create_publisher(String, '/perception/status', 10)
        self.line_hold_pub = self.create_publisher(Bool, '/line/hold', 10)

        self.create_subscription(LaserScan, '/scan', lambda _m: self._touch('scan'), qos_profile_sensor_data)
        self.create_subscription(String, '/perception/terrain_scan_status', lambda _m: self._touch('terrain'), 10)
        self.create_subscription(String, '/vision/detection_status', lambda _m: self._touch('cone'), 10)
        self.create_subscription(String, '/vision/obstacle_status', lambda _m: self._touch('obstacle'), 10)
        self.create_subscription(String, '/line/state', lambda _m: self._touch('line'), 10)
        self.create_subscription(Bool, '/vision/cone_seen', self._on_cone_seen, 10)

        self.create_service(SetBool, '/perception/hold_line', self._on_hold_line)
        self.create_timer(0.5, self._tick)

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _touch(self, key: str):
        self.last_seen[key] = self._now()

    def _on_cone_seen(self, msg: Bool):
        self.cone_seen = msg.data

    def _on_hold_line(self, request, response):
        self.line_hold_pub.publish(Bool(data=request.data))
        response.success = True
        response.message = 'Line follower held' if request.data else 'Line follower released'
        return response

    def _tick(self):
        now = self._now()
        timeout = float(self.get_parameter('stream_timeout').value)
        required = ['scan', 'cone', 'obstacle'] if self.mode == 'mission' else ['scan', 'line']
        ages = {k: (now - self.last_seen[k] if k in self.last_seen else None) for k in required}
        ready = all(age is not None and 0.0 <= age <= timeout for age in ages.values())
        self.ready_pub.publish(Bool(data=ready))
        self.status_pub.publish(String(data=json.dumps({
            't': now,
            'mode': self.mode,
            'ready': ready,
            'cone_seen': self.cone_seen,
            'ages_s': ages,
        })))


def main():
    rclpy.init()
    node = PerceptionManager()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
