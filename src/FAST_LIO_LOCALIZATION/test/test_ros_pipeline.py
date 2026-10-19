"""Synthetic ROS 2 pipeline; require an isolated localhost DDS domain."""
import os
import tempfile
import time
import unittest
from pathlib import Path
import numpy as np
import open3d as o3d
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from fast_lio_localization.core import cloud, fill_pose
from fast_lio_localization.localizer import Localizer
from fast_lio_localization.fusion import Fusion


@unittest.skipUnless(os.environ.get('ROS_DOMAIN_ID','0').isdigit()
    and 1<=int(os.environ.get('ROS_DOMAIN_ID','0'))<=232
    and os.environ.get('ROS_LOCALHOST_ONLY')=='1',
    'Synthetic ROS test requires nonzero ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1')
class PipelineTest(unittest.TestCase):
    def test_transport_icp_fusion(self):
        rng = np.random.default_rng(42)
        points = rng.uniform([-5,-4,-2], [5,4,2], (2500,3))
        correction = np.eye(4)
        correction[:3,3] = [1.0, -0.7, 0.2]
        odom_body = np.eye(4)
        odom_body[:3,3] = [2.0, 1.0, 0.0]
        with tempfile.TemporaryDirectory() as tmp:
            path = str(Path(tmp)/'map.pcd')
            o3d.io.write_point_cloud(path, cloud(points + correction[:3,3]))
            rclpy.init(args=['--ros-args', '-p', 'map_path:='+path,
                '-p', 'map_voxel:=0.05', '-p', 'scan_voxel:=0.05', '-p', 'frequency:=2.0'])
            localizer = Localizer()
            fusion = Fusion()
            driver = rclpy.create_node('synthetic_driver')
            executor = SingleThreadedExecutor()
            for node in (localizer, fusion, driver): executor.add_node(node)
            cloud_pub = driver.create_publisher(PointCloud2, '/cloud_registered', qos_profile_sensor_data)
            odom_pub = driver.create_publisher(Odometry, '/Odometry', qos_profile_sensor_data)
            initial_pub = driver.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
            outputs = []
            driver.create_subscription(Odometry, '/localization', outputs.append, 10)
            def send():
                header = Header(frame_id='camera_init', stamp=driver.get_clock().now().to_msg())
                cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, points.astype(np.float32)))
                odom = Odometry(header=header, child_frame_id='body')
                fill_pose(odom.pose.pose, odom_body)
                odom_pub.publish(odom)
            driver.create_timer(0.1, send)
            try:
                end = time.monotonic()+1.0
                while time.monotonic()<end: executor.spin_once(timeout_sec=0.05)
                self.assertEqual(outputs, [], 'Must not invent a global pose before initialization')
                initial = PoseWithCovarianceStamped()
                initial.header.frame_id = 'map'
                fill_pose(initial.pose.pose, correction @ odom_body)
                initial_pub.publish(initial)
                end = time.monotonic()+20.0
                while not outputs and time.monotonic()<end: executor.spin_once(timeout_sec=0.05)
                self.assertTrue(outputs, 'No fused localization received')
                pose = outputs[-1].pose.pose.position
                np.testing.assert_allclose([pose.x,pose.y,pose.z], [3.0,0.3,0.2], atol=0.03)
                self.assertEqual(outputs[-1].header.frame_id,'map')
                self.assertEqual(outputs[-1].child_frame_id,'body')
            finally:
                executor.shutdown()
                for node in (driver,fusion,localizer): node.destroy_node()
                rclpy.shutdown()

if __name__ == '__main__': unittest.main()
