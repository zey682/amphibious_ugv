"""Planar track-speed integration with heading measured by the mounted IMU.

The raw TrackedVehicle pose is retained on /track/odom_raw. Its yaw integrates
equivalent track travel and includes the configured steering efficiency. This
node uses measured IMU attitude instead; it never subscribes to ground truth.
"""
import json
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, TransformListener


def stamp_seconds(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def normalized(q):
    norm = math.sqrt(sum(value * value for value in q))
    if not math.isfinite(norm) or norm < 1e-8:
        raise ValueError('Invalid orientation quaternion')
    return tuple(value / norm for value in q)


def multiply(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


def conjugate(q):
    return (-q[0], -q[1], -q[2], q[3])


def rotate(q, vector):
    return multiply(multiply(q, (*vector, 0.0)), conjugate(q))[:3]


def yaw(q):
    x, y, z, w = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


class OdomEstimator(Node):
    def __init__(self):
        super().__init__('odom_estimator')
        self.declare_parameter('measurement_timeout', 0.30)
        self.declare_parameter('maximum_integration_step', 0.15)
        self.declare_parameter('use_gnss_position', True)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.broadcaster = TransformBroadcaster(self)
        self.publisher = self.create_publisher(Odometry, '/odom', 10)
        self.diagnostic = self.create_publisher(String, '/odometry/status', 10)
        self.raw = None
        self.last_imu_time = None
        self.last_time = None
        self.yaw_reference = None
        self.previous_yaw = None
        self.previous_speed = 0.0
        self.x = self.y = self.distance = 0.0
        self.state = 'waiting_for_measurements'
        self.last_error = None
        self.gnss_origin = None
        self.gnss_position = None
        self.gnss_samples = []
        self.gnss_velocity = (0.0, 0.0)
        self.world_attitude = None
        self.create_subscription(Odometry, '/track/odom_raw', self.track, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data', self.imu, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, '/gnss/fix', self.gnss, qos_profile_sensor_data)
        self.create_timer(1.0, self.status)

    def track(self, message):
        if math.isfinite(message.twist.twist.linear.x):
            self.raw = message

    def gnss(self, message):
        if self.world_attitude is None or self.yaw_reference is None:
            return
        if not all(math.isfinite(v) for v in [message.latitude, message.longitude]):
            return
        try:
            mount = self.buffer.lookup_transform('base_link', message.header.frame_id, rclpy.time.Time())
        except Exception:
            return
        offset = mount.transform.translation
        lever = rotate(self.world_attitude, (offset.x, offset.y, offset.z))
        if self.gnss_origin is None:
            self.gnss_origin = (message.latitude, message.longitude, lever)
        lat0, lon0, initial_lever = self.gnss_origin
        north = math.radians(message.latitude-lat0)*6378137.0 - (lever[1]-initial_lever[1])
        east = math.radians(message.longitude-lon0)*6378137.0*math.cos(math.radians(lat0)) - (lever[0]-initial_lever[0])
        c, s = math.cos(self.yaw_reference), math.sin(self.yaw_reference)
        x, y = c*east+s*north, -s*east+c*north
        stamp = stamp_seconds(message.header)
        self.gnss_position = (stamp, x, y)
        self.gnss_samples.append((stamp, x, y))
        self.gnss_samples = [sample for sample in self.gnss_samples if stamp-sample[0] <= .8]
        if len(self.gnss_samples) >= 4:
            times = [a[0] for a in self.gnss_samples]
            mean_t = sum(times)/len(times)
            denominator = sum((t-mean_t)**2 for t in times)
            if denominator > .005:
                self.gnss_velocity = tuple(sum((a[0]-mean_t)*a[index] for a in self.gnss_samples)/denominator for index in [1, 2])

    def status(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        timeout = self.get_parameter('measurement_timeout').value
        state = self.state
        if self.last_imu_time is None:
            state = 'waiting_for_imu'
        elif now - self.last_imu_time > timeout:
            state = 'imu_timeout'
        elif self.raw is None:
            state = 'waiting_for_track_odometry'
        elif now - stamp_seconds(self.raw.header) > timeout:
            state = 'track_odometry_timeout'
        self.diagnostic.publish(String(data=json.dumps({
            'state': state, 'last_imu_stamp_s': self.last_imu_time,
            'last_track_stamp_s': stamp_seconds(self.raw.header) if self.raw else None,
            'yaw_origin_rad': self.yaw_reference, 'last_error': self.last_error,
            'last_gnss_stamp_s': self.gnss_position[0] if self.gnss_position else None,
            'sources': ['imu/data attitude and angular velocity', 'track/odom_raw interpolation', 'gnss/fix measured position'],
            'position_model': 'GNSS-assisted planar odometry; no ground-truth topic input'})))

    def imu(self, message):
        current_time = stamp_seconds(message.header)
        self.last_imu_time = current_time
        timeout = self.get_parameter('measurement_timeout').value
        if self.raw is None or abs(current_time - stamp_seconds(self.raw.header)) > timeout:
            self.state = 'track_odometry_timeout'
            self.last_time = None
            return
        try:
            mount = self.buffer.lookup_transform('base_link', message.header.frame_id, rclpy.time.Time())
            rotation = mount.transform.rotation
            base_from_imu = normalized((rotation.x, rotation.y, rotation.z, rotation.w))
            attitude = message.orientation
            world_from_imu = normalized((attitude.x, attitude.y, attitude.z, attitude.w))
            world_from_base = normalized(multiply(world_from_imu, conjugate(base_from_imu)))
            angular_velocity = rotate(base_from_imu, (message.angular_velocity.x,
                                                       message.angular_velocity.y,
                                                       message.angular_velocity.z))
            if not all(math.isfinite(value) for value in angular_velocity):
                raise ValueError('Invalid measured angular velocity')
        except Exception as error:
            self.state = 'waiting_for_imu_transform'
            self.last_error = str(error)
            self.last_time = None
            return
        if self.last_time is not None and current_time < self.last_time:
            self.x = self.y = self.distance = 0.0
            self.yaw_reference = self.last_time = self.previous_yaw = None
        if self.yaw_reference is None:
            self.yaw_reference = yaw(world_from_base)
            self.get_logger().info('Odometry origin initialized from actual IMU attitude')
        self.world_attitude = world_from_base
        reference_inverse = (0.0, 0.0, -math.sin(self.yaw_reference / 2), math.cos(self.yaw_reference / 2))
        orientation = normalized(multiply(reference_inverse, world_from_base))
        heading = yaw(orientation)
        speed = float(self.raw.twist.twist.linear.x)
        dt = current_time - self.last_time if self.last_time is not None else 0.0
        if self.last_time is not None and dt <= 0:
            return
        if self.last_time is not None and dt <= self.get_parameter('maximum_integration_step').value:
            heading_change = math.atan2(math.sin(heading - self.previous_yaw), math.cos(heading - self.previous_yaw))
            midpoint = self.previous_yaw + heading_change / 2
            travel = (speed + self.previous_speed) * dt / 2
            self.x += travel * math.cos(midpoint)
            self.y += travel * math.sin(midpoint)
            self.distance += abs(travel)
            self.state = 'tracking'
        else:
            self.state = 'initialized' if self.last_time is None else 'integration_gap'
        self.last_time, self.previous_yaw, self.previous_speed = current_time, heading, speed
        self.last_error = None
        if self.get_parameter('use_gnss_position').value:
            if self.gnss_position is None or abs(current_time-self.gnss_position[0]) > .8:
                self.state = 'waiting_for_gnss'
                return
            fix_time, measured_x, measured_y = self.gnss_position
            vx, vy = self.gnss_velocity
            age = max(0., current_time-fix_time)
            self.x += .25*(measured_x+vx*age-self.x)
            self.y += .25*(measured_y+vy*age-self.y)
            if len(self.gnss_samples) >= 4:
                speed = vx*math.cos(heading)+vy*math.sin(heading)
            self.state = 'gnss_imu_tracking'
        odometry = Odometry()
        odometry.header.stamp = message.header.stamp
        odometry.header.frame_id = 'odom'
        odometry.child_frame_id = 'base_link'
        odometry.pose.pose.position.x, odometry.pose.pose.position.y = self.x, self.y
        q = odometry.pose.pose.orientation
        q.x, q.y, q.z, q.w = orientation
        odometry.twist.twist.linear.x = speed
        odometry.twist.twist.angular.x, odometry.twist.twist.angular.y, odometry.twist.twist.angular.z = angular_velocity
        # Engineering covariance bounds; these have not been identified from
        # real hardware and are not used as an accuracy claim.
        odometry.pose.covariance[0] = odometry.pose.covariance[7] = 0.01 + 0.002 * self.distance
        odometry.pose.covariance[14] = 1e3  # Vertical position is unobserved.
        for index in [21, 28, 35]:
            odometry.pose.covariance[index] = 0.003
        odometry.twist.covariance[0] = 0.04
        odometry.twist.covariance[35] = 0.003
        self.publisher.publish(odometry)
        transform = TransformStamped()
        transform.header = odometry.header
        transform.child_frame_id = odometry.child_frame_id
        transform.transform.translation.x, transform.transform.translation.y = self.x, self.y
        transform.transform.rotation = q
        stabilized = TransformStamped()
        stabilized.header = odometry.header
        stabilized.child_frame_id = 'base_stabilized'
        stabilized.transform.translation.x, stabilized.transform.translation.y = self.x, self.y
        stabilized.transform.rotation.z = math.sin(heading / 2)
        stabilized.transform.rotation.w = math.cos(heading / 2)
        self.broadcaster.sendTransform([transform, stabilized])


def main():
    rclpy.init()
    node = OdomEstimator()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
