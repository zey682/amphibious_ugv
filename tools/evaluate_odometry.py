"""Compare recorded raw track odometry, IMU-assisted odometry and Gazebo truth.

Ground truth is read only from the supplied bag after the driving experiment.
Each local trajectory is aligned once at the common initial timestamp. No
later pose correction or trajectory fitting is used in the error calculation.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def interpolate(rows, times):
    return np.column_stack([np.interp(times, rows[:, 0], rows[:, column]) for column in range(1, rows.shape[1])])


def align(rows, anchor_time):
    anchor = interpolate(rows, [anchor_time])[0]
    dx, dy = rows[:, 1] - anchor[0], rows[:, 2] - anchor[1]
    c, s = math.cos(anchor[2]), math.sin(anchor[2])
    result = rows.copy()
    result[:, 1], result[:, 2] = c * dx + s * dy, -s * dx + c * dy
    result[:, 3] -= anchor[2]
    return result, {'x_m': float(anchor[0]), 'y_m': float(anchor[1]), 'yaw_rad': float(anchor[2])}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('bag')
    parser.add_argument('output')
    parser.add_argument('--start', type=float, default=None, help='Optional simulation header time, seconds')
    parser.add_argument('--end', type=float, default=None, help='Optional simulation header time, seconds')
    args = parser.parse_args()
    bag, output = Path(args.bag), Path(args.output)
    output.mkdir(parents=True, exist_ok=True)
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    topics = ['/track/odom_raw', '/odom', '/ground_truth/odom']
    samples = {topic: [] for topic in topics}
    imu = []
    while reader.has_next():
        topic, serialized, _ = reader.read_next()
        if topic in samples:
            message = deserialize_message(serialized, Odometry)
            pose, velocity = message.pose.pose, message.twist.twist
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            row = [stamp, pose.position.x, pose.position.y, yaw(pose.orientation), velocity.linear.x, velocity.angular.z]
            if all(math.isfinite(value) for value in row):
                samples[topic].append(row)
        elif topic == '/imu/data':
            message = deserialize_message(serialized, Imu)
            stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
            row = [stamp, yaw(message.orientation), message.angular_velocity.z]
            if all(math.isfinite(value) for value in row):
                imu.append(row)
    if any(len(rows) < 3 for rows in samples.values()):
        raise ValueError('Need at least three valid recorded samples for each of ' + ', '.join(topics))
    data = {}
    for topic, rows in samples.items():
        array = np.asarray(rows)
        array = array[np.argsort(array[:, 0], kind='stable')]
        array = array[np.r_[True, np.diff(array[:, 0]) > 0]]
        array[:, 3] = np.unwrap(array[:, 3])
        data[topic] = array
    start = max(rows[0, 0] for rows in data.values())
    end = min(rows[-1, 0] for rows in data.values())
    if args.start is not None:
        start = max(start, args.start)
    if args.end is not None:
        end = min(end, args.end)
    if end <= start:
        raise ValueError('No common interval after requested time limits')
    anchors = {}
    for topic in topics:
        data[topic], anchors[topic] = align(data[topic], start)
        keep = (data[topic][:, 0] >= start) & (data[topic][:, 0] <= end)
        data[topic] = data[topic][keep]
    truth = data['/ground_truth/odom']
    result = {'bag': str(bag), 'common_simulation_interval_s': [float(start), float(end)],
              'initial_alignment': anchors,
              'method': 'Single initial translation/yaw alignment at common time; subsequent data unchanged. Ground truth used only in offline evaluation. Position and heading errors are time-interpolated against recorded Gazebo truth.',
              'imu_messages': len(imu), 'sources': {},
              'input_sha256': {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in sorted(bag.glob('*.mcap'))}}
    plt.rcParams.update({'font.size': 10, 'axes.grid': True, 'grid.alpha': .3, 'savefig.dpi': 210})
    figure, axes = plt.subplots(3, 2, figsize=(12, 10), constrained_layout=True)
    axes[0, 0].plot(truth[:, 1], truth[:, 2], color='black', lw=2, label='Gazebo truth (evaluation)')
    axes[0, 1].plot(truth[:, 0] - start, truth[:, 3], color='black', lw=2, label='Gazebo truth')
    axes[2, 0].plot(truth[:, 0] - start, truth[:, 5], color='black', lw=2, label='Gazebo truth')
    axes[2, 1].plot(truth[:, 0] - start, truth[:, 4], color='black', lw=2, label='Gazebo truth')
    for topic, label in [('/track/odom_raw', 'Raw track odometry'), ('/odom', 'IMU-assisted odometry')]:
        rows = data[topic]
        reference = interpolate(truth, rows[:, 0])
        difference = rows[:, 1:4] - reference[:, :3]
        position_error = np.hypot(difference[:, 0], difference[:, 1])
        # Unwrapped error shows accumulated extra turns instead of hiding them
        # at the -pi/pi boundary; wrapped error remains available separately.
        heading_error = difference[:, 2]
        wrapped_heading_error = np.arctan2(np.sin(heading_error), np.cos(heading_error))
        moving = abs(reference[:, 4]) > .04
        ratio = rows[moving, 5] / reference[moving, 4]
        stats = {'samples': len(rows), 'position_rmse_m': float(np.sqrt(np.mean(position_error ** 2))),
                 'maximum_position_error_m': float(position_error.max()),
                 'final_position_error_m': float(position_error[-1]),
                 'heading_rmse_rad': float(np.sqrt(np.mean(heading_error ** 2))),
                 'maximum_abs_unwrapped_heading_error_rad': float(abs(heading_error).max()),
                 'final_unwrapped_heading_error_rad': float(heading_error[-1]),
                 'final_wrapped_heading_error_rad': float(wrapped_heading_error[-1]),
                 'yaw_rate_rmse_rad_s': float(np.sqrt(np.mean((rows[:, 5] - reference[:, 4]) ** 2))),
                 'yaw_rate_over_truth_median_when_turning': float(np.median(ratio)) if len(ratio) else None}
        result['sources'][topic] = stats
        name = 'raw_track' if topic == '/track/odom_raw' else 'imu_assisted'
        with (output / (name + '_error.csv')).open('w') as stream:
            writer = csv.writer(stream)
            writer.writerow(['t_s', 'elapsed_s', 'odom_x_m', 'odom_y_m', 'odom_yaw_unwrapped_rad', 'truth_x_m', 'truth_y_m', 'truth_yaw_unwrapped_rad', 'position_error_m', 'heading_error_unwrapped_rad'])
            writer.writerows(zip(rows[:, 0], rows[:, 0] - start, rows[:, 1], rows[:, 2], rows[:, 3], reference[:, 0], reference[:, 1], reference[:, 2], position_error, heading_error))
        axes[0, 0].plot(rows[:, 1], rows[:, 2], label=label)
        axes[0, 1].plot(rows[:, 0] - start, rows[:, 3], label=label)
        axes[1, 0].plot(rows[:, 0] - start, position_error, label=label)
        axes[1, 1].plot(rows[:, 0] - start, heading_error, label=label)
        axes[2, 0].plot(rows[:, 0] - start, rows[:, 5], label=label)
        axes[2, 1].plot(rows[:, 0] - start, rows[:, 4], label=label)
    labels = [('Initial-aligned x (m)', 'Initial-aligned y (m)'), ('Elapsed simulation time (s)', 'Unwrapped yaw (rad)'),
              ('Elapsed simulation time (s)', 'Position error (m)'), ('Elapsed simulation time (s)', 'Unwrapped yaw error (rad)'),
              ('Elapsed simulation time (s)', 'Yaw rate (rad/s)'), ('Elapsed simulation time (s)', 'Longitudinal speed (m/s)')]
    for axis, (xlabel, ylabel) in zip(axes.flat, labels):
        axis.set(xlabel=xlabel, ylabel=ylabel)
        axis.legend(fontsize=8)
    axes[0, 0].set_aspect('equal', adjustable='datalim')
    figure.suptitle('Recorded odometry: raw tracks / IMU-assisted / Gazebo truth')
    for extension in ['png', 'pdf']:
        figure.savefig(output / ('odometry_comparison.' + extension))
    plt.close(figure)
    (output / 'odometry_comparison.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result, indent=2))


if __name__ == '__main__':
    main()
