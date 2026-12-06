"""Shared TF rotation, timestamp, and RGB-D synchronization helpers."""
from collections import deque
import math
import numpy as np


def stamp_seconds(message) -> float:
    return message.header.stamp.sec + message.header.stamp.nanosec * 1e-9


def quaternion_to_rotation_matrix(q) -> np.ndarray:
    norm = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    if not math.isfinite(norm) or norm < 1e-8:
        raise ValueError('Invalid quaternion in TF transform')
    x, y, z, w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class RgbdSynchronizer:
    """Pair buffered color and depth frames within a stamp tolerance."""

    def __init__(self, maxlen: int = 8):
        self.colors = deque(maxlen=maxlen)
        self.depths = deque(maxlen=maxlen)
        self.last_processed = -1.0

    def push_color(self, msg):
        self.colors.append((stamp_seconds(msg), msg))

    def push_depth(self, msg):
        self.depths.append((stamp_seconds(msg), msg))

    def pop_pairs(self, tolerance: float):
        if not self.colors or not self.depths:
            return []
        pairs = []
        for stamp, color_msg in list(self.colors):
            if stamp <= self.last_processed:
                continue
            depth_stamp, depth_msg = min(self.depths, key=lambda pair: abs(pair[0] - stamp))
            skew = abs(depth_stamp - stamp)
            if skew <= tolerance:
                self.last_processed = stamp
                pairs.append((color_msg, depth_msg, skew))
        return pairs
