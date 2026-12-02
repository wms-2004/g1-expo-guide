"""Supplemental low-obstacle observations from a calibrated depth camera."""
from __future__ import annotations

from pathlib import Path
import struct
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener

from .traversal import GroundReference


def low_obstacles(points, ground):
    """Keep supported clusters 5–35 cm above the mapped walking surface."""
    level = ground.to_level(points)
    height = level[:, 2] - ground.at(level[:, :2])
    points = points[np.isfinite(height) & (height >= .05) & (height <= .35)]
    if not len(points):
        return points
    # Retain all significant occupied patches even if the stream is dense.
    cells = np.floor(points / .06).astype(np.int64)
    _, first, counts = np.unique(cells, axis=0, return_index=True, return_counts=True)
    return points[first[counts >= 3]]


class DepthObstacles(Node):
    def __init__(self):
        super().__init__('nav3d_depth_obstacles')
        self.declare_parameter('map_file', '')
        self.declare_parameter('camera_cloud_topic', '/camera/camera/depth/color/points')
        self.declare_parameter('camera_cloud_file', '')
        self.declare_parameter('map_frame', 'map')
        self.ground = GroundReference.load(self.get_parameter('map_file').value)
        self.frame = self.get_parameter('map_frame').value
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.last_frame = -float('inf')
        self.last_stamp = 0
        self.pub = self.create_publisher(PointCloud2, '/nav3d/depth_obstacles',
                                         qos_profile_sensor_data)
        filename = self.get_parameter('camera_cloud_file').value
        if filename:
            self.cloud_file = Path(filename)
            self.create_timer(.15, self.on_snapshot)
        else:
            self.create_subscription(PointCloud2, self.get_parameter('camera_cloud_topic').value,
                                     self.on_cloud, qos_profile_sensor_data)
        self.create_timer(1., self.check_stream)

    def check_stream(self):
        if time.monotonic() - self.last_frame > 1.:
            self.get_logger().warning('等待有效深度点云及采集时刻的相机 TF',
                                      throttle_duration_sec=5.)

    def on_cloud(self, msg):
        try:
            points = point_cloud2.read_points_numpy(
                msg, field_names=('x', 'y', 'z'), skip_nans=True).reshape(-1, 3)
        except (ValueError, TypeError, AssertionError):
            return
        self.publish_cloud(points, Time.from_msg(msg.header.stamp), msg.header.frame_id)

    def on_snapshot(self):
        try:
            with self.cloud_file.open('rb') as stream:
                data = stream.read(1024 * 1024)
        except OSError:
            return
        if len(data) < 16 or len(data) == 1024 * 1024 or (len(data)-16) % 12 or data[:8] != b'G1DEPTH1':
            return
        timestamp, = struct.unpack_from('<Q', data, 8)
        if timestamp <= self.last_stamp:
            return
        points = np.frombuffer(data, dtype='<f4', offset=16).reshape(-1, 3)
        self.publish_cloud(points, Time(nanoseconds=timestamp), 'camera_depth_optical_frame')

    def publish_cloud(self, points, stamp, frame):
        age = (self.get_clock().now().nanoseconds - stamp.nanoseconds) * 1e-9
        if not frame or not stamp.nanoseconds or not -.05 <= age <= .5:
            return
        now = time.monotonic()
        if now - self.last_frame < .15:
            return
        try:
            transform = self.tf.lookup_transform(self.frame, frame, stamp).transform
        except TransformException:
            return
        ranges = np.einsum('ij,ij->i', points, points)
        points = points[(ranges >= .25**2) & (ranges <= 3.0**2)]
        q, t = transform.rotation, transform.translation
        points = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(points) + [t.x, t.y, t.z]
        points = low_obstacles(points, self.ground)
        self.pub.publish(point_cloud2.create_cloud_xyz32(
            Header(frame_id=self.frame, stamp=stamp.to_msg()), points.astype(np.float32)))
        self.last_frame = now
        self.last_stamp = stamp.nanoseconds


def main():
    rclpy.init()
    node = DepthObstacles()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
