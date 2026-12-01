#!/usr/bin/python3
"""Fuse staggered depth captures using EACH capture's estimated wheel-odom TF."""
from collections import deque
import math
import time

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformListener, TransformException


def transform_matrix(transform):
    q = transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    n = math.sqrt(x*x+y*y+z*z+w*w)
    if n < 1e-8:
        raise ValueError("invalid quaternion")
    x, y, z, w = x/n, y/n, z/n, w/n
    out = np.eye(4)
    out[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                  [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                  [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    t = transform.translation
    out[:3, 3] = [t.x, t.y, t.z]
    return out


def decode_cloud_xyz(msg):
    fields = {f.name: f for f in msg.fields}
    if any(k not in fields or fields[k].datatype != PointField.FLOAT32 for k in ("x", "y", "z")):
        raise ValueError("cloud requires float32 XYZ")
    endian = ">" if msg.is_bigendian else "<"
    return np.stack([np.ndarray((msg.height, msg.width), dtype=endian+"f4", buffer=msg.data,
                               offset=fields[k].offset, strides=(msg.row_step, msg.point_step)).ravel()
                     for k in ("x", "y", "z")], axis=1)


def encode_xyz_cloud(points, stamp, frame="base_link"):
    msg = PointCloud2()
    msg.header.stamp, msg.header.frame_id = stamp, frame
    msg.height, msg.width = 1, len(points)
    msg.fields = [PointField(name=k, offset=4*i, datatype=PointField.FLOAT32, count=1)
                  for i, k in enumerate(("x", "y", "z"))]
    msg.point_step, msg.row_step = 12, 12*len(points)
    msg.is_dense = True
    msg.data = np.asarray(points, dtype="<f4").tobytes()
    return msg


class DepthFusionNode(Node):
    def __init__(self):
        super().__init__("depth_cloud_fusion")
        self.buffer = Buffer(cache_time=Duration(seconds=10))
        self.listener = TransformListener(self.buffer, self)
        self.frames = [deque(maxlen=3) for _ in range(4)]
        self.subscriptions_ = []
        for i, name in enumerate(("front", "left", "back", "right")):
            self.subscriptions_.append(self.create_subscription(
                PointCloud2, f"/sensors/cameras/{name}/points",
                lambda msg, i=i: self.frames[i].append((msg, time.monotonic())), qos_profile_sensor_data))
        self.pub = self.create_publisher(PointCloud2, "/sensors/depth_cloud", qos_profile_sensor_data)
        self.last_stamp = 0
        self.timer = self.create_timer(0.025, self.publish_fused_capture)

    def publish_fused_capture(self):
        if any(not q for q in self.frames):
            return
        selected = [q[-1] for q in self.frames]
        stamps = [Time.from_msg(msg.header.stamp) for msg, _ in selected]
        ref = max(stamps, key=lambda t: t.nanoseconds)
        if ref.nanoseconds <= self.last_stamp or max(time.monotonic()-t for _, t in selected) > 1:
            return
        # Never pair a stale camera with a new capture, even if TF is available.
        if ref.nanoseconds-min(s.nanoseconds for s in stamps) > 110_000_000:
            return
        try:
            reference = transform_matrix(self.buffer.lookup_transform("odom", "base_link", ref).transform)
            inverse = np.linalg.inv(reference)
            parts = []
            for (msg, _), stamp in zip(selected, stamps):
                mount_at_capture = transform_matrix(self.buffer.lookup_transform("odom", msg.header.frame_id, stamp).transform)
                points = decode_cloud_xyz(msg)
                points = points[np.isfinite(points).all(axis=1)]
                points = points[np.linalg.norm(points, axis=1) <= 8.0]
                transform = inverse @ mount_at_capture
                points = points @ transform[:3, :3].T + transform[:3, 3]
                # Keep ground and low obstacles for mapping, remove overhead canopy.
                parts.append(points[(points[:, 2] > -0.15) & (points[:, 2] < 2.0)])
            points = np.concatenate(parts)
            if len(points) < 100:
                return
            _, indices = np.unique(np.floor(points/0.06).astype(np.int32), axis=0, return_index=True)
            self.pub.publish(encode_xyz_cloud(points[indices], ref.to_msg()))
            self.last_stamp = ref.nanoseconds
        except (TransformException, ValueError, np.linalg.LinAlgError):
            # Wait for exact-time odom; never use latest TF as an approximation.
            return


def run_depth_fusion():
    rclpy.init()
    node = DepthFusionNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    run_depth_fusion()