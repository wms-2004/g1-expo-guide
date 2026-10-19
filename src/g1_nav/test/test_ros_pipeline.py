"""Synthetic real ROS transport. No robot commands leave isolated ROS domain."""
import math
import os
import time
import unittest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from g1_nav.adapter import Adapter
from g1_nav.gate import Gate


@unittest.skipUnless(os.environ.get('ROS_DOMAIN_ID','0').isdigit()
    and 1<=int(os.environ.get('ROS_DOMAIN_ID','0'))<=232
    and os.environ.get('ROS_LOCALHOST_ONLY')=='1',
    'Synthetic ROS test requires nonzero ROS_DOMAIN_ID and ROS_LOCALHOST_ONLY=1')
class PipelineTest(unittest.TestCase):
    def test_transport_and_stale_localization(self):
        rclpy.init()
        adapter, gate = Adapter(), Gate()
        fixture = rclpy.create_node('nav_test')
        executor = SingleThreadedExecutor()
        for node in (adapter, gate, fixture):
            executor.add_node(node)
        odom_pub = fixture.create_publisher(Odometry, '/Odometry', qos_profile_sensor_data)
        scan_pub = fixture.create_publisher(PointCloud2, '/cloud_registered', qos_profile_sensor_data)
        correction_pub = fixture.create_publisher(Odometry, '/map_to_odom', 1)
        command_pub = fixture.create_publisher(Twist, '/nav/cmd_vel_smoothed', 10)
        results, odoms, clouds = [], [], []
        fixture.create_subscription(Twist, '/cmd_vel', results.append, 10)
        fixture.create_subscription(Odometry, '/nav/odom', odoms.append, 10)
        fixture.create_subscription(PointCloud2, '/nav/obstacles', clouds.append, qos_profile_sensor_data)

        def spin(duration):
            deadline = time.monotonic()+duration
            while time.monotonic() < deadline:
                executor.spin_once(timeout_sec=0.01)

        def publish_frame(i, correction=True):
            stamp = fixture.get_clock().now().to_msg()
            stamp.sec -= 22  # Actual G1 clock offset must not break navigation TF.
            odom = Odometry()
            odom.header = Header(frame_id='camera_init', stamp=stamp)
            odom.child_frame_id = 'body'
            odom.pose.pose.orientation.x = 1.0
            odom.pose.pose.position.x = 3.0 + i*0.01
            scan = point_cloud2.create_cloud_xyz32(odom.header,
                [[5.0, 0.0, -0.2], [5.0, 0.0, -1.3], [5.0, 0.0, 1.0]])
            odom_pub.publish(odom)
            scan_pub.publish(scan)
            command = Twist()
            command.linear.x = 0.2
            command_pub.publish(command)
            if correction:
                msg = Odometry()
                msg.header.frame_id = 'map'
                msg.child_frame_id = 'camera_init'
                msg.pose.pose.orientation.w = 1.0
                correction_pub.publish(msg)
            spin(0.08)

        try:
            spin(0.3)
            for i in range(10):
                publish_frame(i)
            self.assertTrue(odoms)
            self.assertEqual(odoms[-1].child_frame_id, 'nav_base')
            self.assertAlmostEqual(odoms[-1].pose.pose.orientation.w, 1.0)
            self.assertGreater(odoms[-1].twist.twist.linear.x, 0.0)
            self.assertEqual(clouds[-1].width, 1)
            self.assertTrue(any(msg.linear.x > 0 for msg in results))
            self.assertLess(abs(fixture.get_clock().now().nanoseconds/1e9 -
                (odoms[-1].header.stamp.sec + odoms[-1].header.stamp.nanosec/1e9)), 1.0)
            gate.times[3] = time.monotonic()-7.0
            for i in range(10, 14):
                publish_frame(i, correction=False)
            self.assertEqual(results[-1].linear.x, 0.0)
            gate.reset(PoseWithCovarianceStamped())
            self.assertEqual(gate.times[3], -math.inf)
            # Sensor outage also inhibits commands even after valid ICP.
            gate.times[2] = time.monotonic()-2.0
            gate.touch(0)
            gate.touch(1)
            gate.touch(3)
            spin(0.08)
            self.assertEqual(results[-1].linear.x, 0.0)
        finally:
            executor.shutdown()
            for node in (adapter, gate, fixture):
                node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
