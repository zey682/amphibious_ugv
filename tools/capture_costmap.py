"""Capture a received costmap and mark the cone measured through the ROS TF tree."""
import argparse
import json
import math
import time
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.transforms import Affine2D
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import PointStamped
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs


def stamp(header):
    return header.stamp.sec + header.stamp.nanosec * 1e-9


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('output', help='Directory for the received data, plot and metadata')
    parser.add_argument('--topic', default='/global_costmap/costmap')
    parser.add_argument('--timeout', type=float, default=30)
    parser.add_argument('--allow-no-cone', action='store_true', help='Save a map even without a cone message')
    args = parser.parse_args()
    out = Path(args.output)
    out.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = Node('costmap_capture', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    data = {'map': None, 'cone': None, 'map_messages': 0, 'cone_messages': 0}
    def receive_map(message):
        data['map'], data['map_messages'] = message, data['map_messages'] + 1
    def receive_cone(message):
        data['cone'], data['cone_messages'] = message, data['cone_messages'] + 1
    subscriptions = [node.create_subscription(OccupancyGrid, args.topic, receive_map, 10),
                     node.create_subscription(PointStamped, '/vision/cone_center', receive_cone, 10)]
    started = time.monotonic()
    last_error = None
    result = None
    try:
        while time.monotonic() - started < args.timeout:
            rclpy.spin_once(node, timeout_sec=.05)
            message, point = data['map'], data['cone']
            if message is None or (point is None and not args.allow_no_cone):
                continue
            frame = message.header.frame_id or 'map'
            try:
                measured = buffer.transform(point, frame, timeout=rclpy.duration.Duration(seconds=.03)) if point else None
                robot = buffer.lookup_transform(frame, 'base_link', rclpy.time.Time())
            except Exception as error:
                last_error = str(error)
                continue
            array = np.asarray(message.data, dtype=np.int16).reshape(message.info.height, message.info.width)
            np.save(out / 'global_costmap.npy', array)
            info = message.info
            q = info.origin.orientation
            origin_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            metadata = {'success': True, 'topic': args.topic, 'frame': frame,
                        'map_stamp_s': stamp(message.header), 'origin_x': info.origin.position.x,
                        'origin_y': info.origin.position.y, 'origin_yaw_rad': origin_yaw,
                        'resolution': info.resolution, 'width': info.width, 'height': info.height,
                        'map_messages': data['map_messages'], 'cone_messages': data['cone_messages'],
                        'robot_measured_xy_m': [robot.transform.translation.x, robot.transform.translation.y],
                        'method': 'Received OccupancyGrid; cone_center transformed at its message timestamp using actual TF. No hard-coded start, target or cone location.'}
            if measured is not None:
                dx, dy = measured.point.x - info.origin.position.x, measured.point.y - info.origin.position.y
                c, s = math.cos(origin_yaw), math.sin(origin_yaw)
                ix = math.floor((c * dx + s * dy) / info.resolution)
                iy = math.floor((-s * dx + c * dy) / info.resolution)
                cost = int(array[iy, ix]) if 0 <= ix < info.width and 0 <= iy < info.height else None
                metadata['cone'] = {'source_frame': point.header.frame_id, 'source_stamp_s': stamp(point.header),
                                    'measured_xy_m': [measured.point.x, measured.point.y], 'grid_cell': [ix, iy], 'observed_cost': cost}
            fig, ax = plt.subplots(figsize=(9, 8), constrained_layout=True)
            extent = [0, info.width * info.resolution, 0, info.height * info.resolution]
            image_transform = Affine2D().rotate(origin_yaw).translate(info.origin.position.x, info.origin.position.y) + ax.transData
            image = ax.imshow(array, origin='lower', extent=extent, transform=image_transform,
                              vmin=-1, vmax=100, cmap='viridis', interpolation='nearest')
            corners = np.array([[extent[0], extent[2]], [extent[1], extent[2]], [extent[1], extent[3]], [extent[0], extent[3]]])
            rotation = np.array([[math.cos(origin_yaw), -math.sin(origin_yaw)], [math.sin(origin_yaw), math.cos(origin_yaw)]])
            corners = corners @ rotation.T + [info.origin.position.x, info.origin.position.y]
            ax.set_xlim(corners[:, 0].min(), corners[:, 0].max())
            ax.set_ylim(corners[:, 1].min(), corners[:, 1].max())
            ax.scatter(*metadata['robot_measured_xy_m'], marker='s', s=35, color='white', edgecolor='black', label='Actual robot TF')
            if measured is not None:
                ax.scatter(measured.point.x, measured.point.y, marker='x', s=90, linewidths=2, color='orange', label=f'Visual cone, cell cost {metadata["cone"]["observed_cost"]}')
            ax.set(xlabel=f'{frame} x (m)', ylabel=f'{frame} y (m)', aspect='equal', title='Received Nav2 global costmap')
            ax.legend(loc='upper right')
            fig.colorbar(image, ax=ax, label='Occupancy display value (-1 unknown; 0 free; 100 occupied)')
            fig.savefig(out / 'global_costmap.png', dpi=200)
            fig.savefig(out / 'global_costmap.pdf')
            plt.close(fig)
            (out / 'costmap_metadata.json').write_text(json.dumps(metadata, indent=2))
            result = metadata
            print(json.dumps({'saved': str(out), **metadata}, indent=2), flush=True)
            return 0
        failure = {'success': False, 'timeout_wall_seconds': args.timeout, 'map_messages': data['map_messages'],
                   'cone_messages': data['cone_messages'], 'last_tf_error': last_error,
                   'message': 'Timed out waiting for costmap, visual cone measurement and valid TF'}
        (out / 'costmap_capture_failure.json').write_text(json.dumps(failure, indent=2))
        print(json.dumps(failure, indent=2), flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
