#!/usr/bin/env python3
import argparse
import time
import rclpy
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import PoseWithCovarianceStamped
from scipy.spatial.transform import Rotation


def main():
    parser = argparse.ArgumentParser(description='Initial pose: x y z yaw pitch roll (radians)')
    for name in ('x', 'y', 'z', 'yaw', 'pitch', 'roll'):
        parser.add_argument(name, type=float)
    parser.add_argument('--frame', default='map')
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node = rclpy.create_node('publish_initial_pose')
    pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    try:
        deadline = time.monotonic() + 5.0
        while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if pub.get_subscription_count() == 0:
            raise RuntimeError('No /initialpose subscriber discovered in 5 seconds')
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = args.frame
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z = args.x, args.y, args.z
        q = Rotation.from_euler('xyz', [args.roll, args.pitch, args.yaw]).as_quat()
        msg.pose.pose.orientation.x, msg.pose.pose.orientation.y, msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = map(float, q)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.07
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.5)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
