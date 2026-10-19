import rclpy
import signal
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster
from .core import pose_matrix, fill_pose


class Fusion(Node):
    def __init__(self):
        super().__init__('transform_fusion')
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        self.odom_frame = self.declare_parameter('odom_frame', 'camera_init').value
        self.body_frame = self.declare_parameter('body_frame', 'body').value
        topic = self.declare_parameter('odom_topic', '/Odometry').value
        frequency = self.declare_parameter('tf_frequency', 50.0).value
        self.transform = None
        self.br = TransformBroadcaster(self)
        self.pub = self.create_publisher(Odometry, '/localization', 10)
        self.create_subscription(Odometry, '/map_to_odom', self.correction, 1)
        self.create_subscription(Odometry, topic, self.odom, qos_profile_sensor_data)
        self.create_timer(1.0 / frequency, self.broadcast)

    def correction(self, msg):
        if msg.header.frame_id == self.map_frame and msg.child_frame_id == self.odom_frame:
            self.transform = pose_matrix(msg.pose.pose)

    def broadcast(self):
        if self.transform is None:
            return
        msg = TransformStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.child_frame_id = self.odom_frame
        pose = fill_pose(Odometry().pose.pose, self.transform)
        msg.transform.translation.x = pose.position.x
        msg.transform.translation.y = pose.position.y
        msg.transform.translation.z = pose.position.z
        msg.transform.rotation = pose.orientation
        self.br.sendTransform(msg)

    def odom(self, msg):
        if self.transform is None or msg.header.frame_id != self.odom_frame or msg.child_frame_id != self.body_frame:
            return
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.map_frame
        out.child_frame_id = msg.child_frame_id
        fill_pose(out.pose.pose, self.transform @ pose_matrix(msg.pose.pose))
        out.twist = msg.twist
        self.pub.publish(out)


def main():
    rclpy.init()
    node = Fusion()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
