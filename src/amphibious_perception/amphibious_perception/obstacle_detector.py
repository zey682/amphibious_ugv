"""Project RGB-D floating debris and orange obstacles into costmap PointCloud2."""
import json
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from .common import RgbdSynchronizer, quaternion_to_rotation_matrix, stamp_seconds


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('obstacle_detector')
        self.declare_parameter('output', '/evidence/06_连续任务/数据/任务运行')
        self.out = Path(self.get_parameter('output').value)
        self.out.mkdir(parents=True, exist_ok=True)
        self.log = (self.out / 'visual_observations.jsonl').open('w')
        self.last_saved = -10.0
        self.k = None
        self.sync = RgbdSynchronizer(maxlen=8)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.cloud = self.create_publisher(PointCloud2, '/vision/obstacle_points', 10)
        self.debug = self.create_publisher(Image, '/vision/obstacle_debug', 10)
        self.status = self.create_publisher(String, '/vision/obstacle_status', 10)
        self.create_subscription(CameraInfo, '/depth_front/camera_info', lambda m: setattr(self, 'k', m.k), qos_profile_sensor_data)
        self.create_subscription(Image, '/depth_front/image', self.color, qos_profile_sensor_data)
        self.create_subscription(Image, '/depth_front/depth', self.depth_cb, qos_profile_sensor_data)

    def color(self, m):
        self.sync.push_color(m)
        self.process_pairs()

    def depth_cb(self, m):
        self.sync.push_depth(m)
        self.process_pairs()

    def process_pairs(self):
        if self.k is None:
            return
        for color_msg, depth_msg, skew in self.sync.pop_pairs(0.03):
            self.detect(color_msg, depth_msg, skew)

    def detect(self, color_msg, depth_msg, skew):
        stamp = stamp_seconds(depth_msg)
        if depth_msg.encoding != '32FC1':
            return
        raw_color = np.frombuffer(color_msg.data, np.uint8).reshape(color_msg.height, color_msg.step)[:, :color_msg.width * 3].reshape(color_msg.height, color_msg.width, 3)
        rgb = cv2.cvtColor(raw_color, cv2.COLOR_BGR2RGB) if color_msg.encoding == 'bgr8' else raw_color
        d = np.frombuffer(depth_msg.data, np.float32).reshape(depth_msg.height, depth_msg.step // 4)[:, :depth_msg.width]
        if d.shape != rgb.shape[:2]:
            return
        try:
            t = self.buffer.lookup_transform('base_link', depth_msg.header.frame_id, rclpy.time.Time())
            rot = quaternion_to_rotation_matrix(t.transform.rotation)
        except Exception:
            return
        p = t.transform.translation
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        brown = cv2.inRange(hsv, np.array([3, 45, 25]), np.array([36, 255, 205]))
        orange = cv2.inRange(hsv, np.array([0, 110, 90]), np.array([25, 255, 255]))
        mask = cv2.bitwise_or(brown, orange)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        points = []
        objects = []
        display = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        for i in range(1, n):
            x, y, w, h, area = map(int, stats[i])
            if area < 10:
                continue
            rows, cols = np.nonzero(labels == i)
            depth = d[rows, cols]
            good = np.isfinite(depth) & (depth > 0.30) & (depth < 8.0)
            rows, cols, depth = rows[good], cols[good], depth[good]
            if len(depth) < 8:
                continue
            xyz = np.column_stack(((cols - self.k[2]) * depth / self.k[0], (rows - self.k[5]) * depth / self.k[4], depth))
            base = xyz @ rot.T + np.array([p.x, p.y, p.z])
            # Exclude vehicle hull, ground soil, and water surface in base_link frame.
            keep = (base[:, 0] > 0.65) & (base[:, 2] > 0.30) & (base[:, 2] < 1.6) & (abs(base[:, 1]) < 4.0)
            selected = xyz[keep]
            if len(selected) < 8:
                continue
            selected = selected[::max(1, len(selected) // 250)]
            extent = np.ptp(base[keep], axis=0)
            if extent[0] > 4 or extent[1] > 4 or extent[2] < 0.10:
                continue
            points.extend(selected.tolist())
            orange_share = float(np.count_nonzero(orange[rows[keep], cols[keep]])) / int(np.count_nonzero(keep))
            label = 'orange marker' if orange_share > 0.55 else 'brown debris candidate'
            objects.append({'label': label, 'bbox': [x, y, w, h], 'pixel_support': int(np.count_nonzero(keep)), 'median_depth_m': float(np.median(depth[keep])), 'base_extent_m': extent.tolist()})
            cv2.rectangle(display, (x, y), (x + w, y + h), (0, 255, 255), 1)
            cv2.putText(display, f'{label} {np.median(depth[keep]):.1f}m', (x, max(12, y - 4)), cv2.FONT_HERSHEY_SIMPLEX, 0.32, (0, 255, 255), 1)
        self.cloud.publish(point_cloud2.create_cloud_xyz32(depth_msg.header, points))
        result = {'t': stamp, 'objects': objects, 'points': len(points), 'rgb_depth_skew_s': skew, 'method': 'HSV + depth + TF projection'}
        self.log.write(json.dumps(result) + '\n')
        self.log.flush()
        self.status.publish(String(data=json.dumps(result)))
        im = Image()
        im.header = depth_msg.header
        im.height = depth_msg.height
        im.width = depth_msg.width
        im.encoding = 'bgr8'
        im.step = depth_msg.width * 3
        im.data = display.tobytes()
        self.debug.publish(im)
        if stamp - self.last_saved >= 5:
            cv2.imwrite(str(self.out / f'视觉_{stamp:09.2f}.png'), display)
            self.last_saved = stamp
            raw = self.out / '原始RGBD'
            raw.mkdir(exist_ok=True)
            cv2.imwrite(str(raw / f'rgb_{stamp:09.2f}.png'), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            np.save(raw / f'depth_{stamp:09.2f}.npy', d)
            (raw / 'camera_info.json').write_text(json.dumps({'k': list(self.k), 'optical_frame': depth_msg.header.frame_id, 'base_from_optical_translation': [p.x, p.y, p.z], 'base_from_optical_quaternion': [t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w]}))

def main():
    rclpy.init();node=ObstacleDetector()
    try:rclpy.spin(node)
    finally:
        node.log.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
