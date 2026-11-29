"""Detect orange tapered objects, validate registered depth, and publish surfaces."""
from collections import deque
import json
from pathlib import Path
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, PointCloud2
from sensor_msgs_py import point_cloud2
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool, String


def orange_candidates(rgb, minimum_area=24):
    """Return color/shape candidates; score is a heuristic, not a model probability."""
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    mask = cv2.inRange(hsv, np.array([0, 130, 90]), np.array([17, 255, 255]))
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    count, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    candidates = []
    for index in range(1, count):
        x, y, width, height, area = map(int, stats[index])
        if area < minimum_area or height < 0.7 * width or height > 5 * width:
            continue
        component = labels[y:y + height, x:x + width] == index
        band = max(1, height // 4)
        upper = np.count_nonzero(component[:band], axis=1).mean()
        lower = np.count_nonzero(component[-band:], axis=1).mean()
        taper = float((lower + 1) / (upper + 1))
        # A cone widens downwards; broad rectangles and roof lines are rejected.
        if taper < 1.20:
            continue
        fill = area / (width * height)
        score = float(min(1, taper / 3) * min(1, fill / 0.55))
        candidates.append({'label': index, 'bbox': [x, y, width, height],
                           'area': area, 'taper': taper, 'shape_score': score})
    return labels, candidates


def merge_reflective_bands(candidates):
    """Join aligned orange fragments separated by one cone's white band."""
    merged = []
    for candidate in candidates:
        destination = None
        x, y, width, height = candidate['bbox']
        for previous in merged:
            px, py, pw, ph = previous['bbox']
            overlap = min(x+width, px+pw)-max(x, px)
            gap = max(0, y-(py+ph), py-(y+height))
            same_depth = abs(previous['median_depth_m']-candidate['median_depth_m']) < .25
            if overlap > .4*min(width, pw) and gap < max(6, .7*max(height, ph)) and same_depth:
                destination = previous
                break
        if destination is None:
            merged.append(candidate)
            continue
        points = np.concatenate([destination['points'], candidate['points']])
        px, py, pw, ph = destination['bbox']
        left, top = min(x, px), min(y, py)
        destination.update(bbox=[left, top, max(x+width, px+pw)-left, max(y+height, py+ph)-top],
                           points=points, optical_center_m=np.median(points, axis=0),
                           surface_size_m=np.ptp(points, axis=0).tolist(),
                           median_depth_m=float(np.median(points[:, 2])),
                           area=destination['area']+candidate['area'],
                           merged_color_fragments=destination.get('merged_color_fragments', 1)+1)
    return merged


class ConeDetector(Node):
    def __init__(self):
        super().__init__('cone_detector')
        defaults = {'enabled': True,
                    'output': '/evidence/06_连续任务/数据/任务运行/锥桶检测',
                    'minimum_area': 24, 'maximum_range': 8.0,
                    'depth_tolerance': 0.03, 'save_interval': 2.0}
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.out = Path(self.get_parameter('output').value)
        self.out.mkdir(parents=True, exist_ok=True)
        self.log = (self.out / 'detections.jsonl').open('w')
        self.k = None
        self.bridge = CvBridge()
        self.colors = deque(maxlen=6)
        self.depths = deque(maxlen=6)
        self.last_processed = -1.0
        self.saved = -10.0
        self.pub = self.create_publisher(PointCloud2, '/vision/cone_points', 10)
        self.center = self.create_publisher(PointStamped, '/vision/cone_center', 10)
        self.seen = self.create_publisher(Bool, '/vision/cone_seen', 10)
        self.debug = self.create_publisher(Image, '/vision/debug_image', 10)
        self.status = self.create_publisher(String, '/vision/detection_status', 10)
        self.create_subscription(CameraInfo, '/depth_front/camera_info', self.info,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/depth_front/depth', self.depth_cb,
                                 qos_profile_sensor_data)
        self.create_subscription(Image, '/depth_front/image', self.image_cb,
                                 qos_profile_sensor_data)

    @staticmethod
    def stamp(message):
        return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9

    def info(self, message):
        self.k = message.k
        self.process_pairs()

    def depth_cb(self, message):
        self.depths.append((self.stamp(message), message))
        self.process_pairs()

    def image_cb(self, message):
        self.colors.append((self.stamp(message), message))
        self.process_pairs()

    def process_pairs(self):
        if self.k is None or not self.depths:
            return
        tolerance = self.get_parameter('depth_tolerance').value
        for stamp, color_msg in list(self.colors):
            if stamp <= self.last_processed:
                continue
            depth_stamp, depth_msg = min(self.depths, key=lambda pair: abs(pair[0] - stamp))
            if abs(depth_stamp - stamp) > tolerance:
                continue
            self.last_processed = stamp
            self.detect(color_msg, depth_msg, abs(depth_stamp - stamp))

    def detect(self, message, depth_message, sync_error):
        stamp = self.stamp(message)
        rgb = self.bridge.imgmsg_to_cv2(message, desired_encoding='rgb8')
        depth = self.bridge.imgmsg_to_cv2(depth_message, desired_encoding='32FC1')
        if depth.shape != rgb.shape[:2]:
            self.get_logger().error('Registered color and depth sizes differ')
            return
        labels, candidates = orange_candidates(rgb, self.get_parameter('minimum_area').value)
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        accepted = []
        for candidate in candidates:
            rows, cols = np.nonzero(labels == candidate['label'])
            z = depth[rows, cols]
            valid = np.isfinite(z) & (z > 0.15) & (z < self.get_parameter('maximum_range').value)
            rows, cols, z = rows[valid], cols[valid], z[valid]
            if len(z) < 12:
                continue
            median_depth = float(np.median(z))
            same_surface = abs(z - median_depth) < max(0.15, median_depth * 0.12)
            rows, cols, z = rows[same_surface], cols[same_surface], z[same_surface]
            if len(z) < 12:
                continue
            points = np.column_stack(((cols - self.k[2]) * z / self.k[0],
                                      (rows - self.k[5]) * z / self.k[4], z)).astype(np.float32)
            extent = np.ptp(points, axis=0)
            # Estimated size rejects orange facades and small distant texture marks.
            if not (0.08 <= extent[0] <= 1.2 and 0.12 <= extent[1] <= 1.4):
                continue
            candidate.update(points=points[::3], optical_center_m=np.median(points, axis=0),
                             surface_size_m=extent.tolist(), median_depth_m=median_depth,
                             depth_inlier_fraction=float(same_surface.mean()))
            accepted.append(candidate)
        accepted = merge_reflective_bands(accepted)
        enabled = self.get_parameter('enabled').value
        for candidate in accepted:
            x, y, width, height = candidate['bbox']
            cv2.rectangle(bgr, (x, y), (x + width, y + height), (0, 255, 0), 2)
            cv2.putText(bgr, f"cone {candidate['median_depth_m']:.2f}m", (x, max(12, y - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)
        if accepted and enabled:
            points = np.concatenate([candidate['points'] for candidate in accepted])
            self.pub.publish(point_cloud2.create_cloud_xyz32(message.header, points))
            nearest = min(accepted, key=lambda candidate: candidate['median_depth_m'])
            center = PointStamped()
            center.header = message.header
            center.point.x, center.point.y, center.point.z = map(float, nearest['optical_center_m'])
            self.center.publish(center)
        self.seen.publish(Bool(data=bool(accepted) and enabled))
        records = [{k: (v.tolist() if isinstance(v, np.ndarray) else v)
                    for k, v in candidate.items() if k not in ['points', 'label']}
                   for candidate in accepted]
        record = {'t': stamp, 'enabled': enabled, 'backend': 'color_depth_shape',
                  'sync_error_seconds': sync_error, 'frame': message.header.frame_id,
                  'candidate_count': len(candidates), 'accepted': records}
        self.status.publish(String(data=json.dumps(record)))
        self.log.write(json.dumps(record) + '\n')
        self.log.flush()
        cv2.putText(bgr, f"color+depth / {'ON' if enabled else 'OFF'} / {len(accepted)} cone(s)",
                    (5, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.42, (255, 255, 255), 1)
        debug_msg = self.bridge.cv2_to_imgmsg(bgr, encoding='bgr8')
        debug_msg.header = message.header
        self.debug.publish(debug_msg)
        if stamp - self.saved >= self.get_parameter('save_interval').value:
            cv2.imwrite(str(self.out / f'detection_{stamp:08.2f}.png'), bgr)
            self.saved = stamp


def main():
    rclpy.init()
    node = ConeDetector()
    try:
        rclpy.spin(node)
    finally:
        node.log.close()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
